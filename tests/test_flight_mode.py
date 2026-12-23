"""Pause, Resume, Return and Land, against a stand-in aircraft that can misbehave."""

from __future__ import annotations

import inspect
import threading
import uuid
import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from gcs.link.state import VehicleState, apply_message, not_airborne_because
from tests.test_preflight_service import (  # noqa: F401 — connect is a fixture
    Aircraft, Msg, PiCamera, _svc, connect, heartbeat,
)

MODES = {"AUTO": 3, "LOITER": 5, "RTL": 6, "LAND": 9}
ON_GROUND, IN_AIR, TAKING_OFF, LANDING = 1, 2, 3, 4


class Flying(Aircraft):
    """Armed, in the air, in GUIDED. Obeys mode commands unless told otherwise."""

    def __init__(self, armed=True, landed=IN_AIR, height=40.0, obey=True, lose_commands=0,
                 report=True):
        super().__init__()
        self.report = report  # False: obeys, but its heartbeats are lost for now
        self.armed, self.landed, self.height = armed, landed, height
        self.obey, self.lose_commands, self.commands = obey, lose_commands, []
        self.set(4)

    def set(self, mode):
        self.beats = [heartbeat(self.armed, custom_mode=mode)]

    def command_long_send(self, _system, component, command, _confirm, flag, mode, *_):
        assert (component, command, flag) == (1, 176, 1), "only mode changes may be sent"
        self.commands.append(mode)
        if self.lose_commands:
            self.lose_commands -= 1
        elif self.obey:
            self.inbox.insert(0, Msg(kind="COMMAND_ACK", command=176, result=0))
            if self.report:
                self.set(mode)
        else:
            self.inbox.append(Msg(kind="COMMAND_ACK", command=176, result=4))

    def recv_match(self, **_):
        if not self.inbox and self.landed is not None:
            self.inbox += [
                Msg(kind="EXTENDED_SYS_STATE", landed_state=self.landed),
                Msg(kind="GLOBAL_POSITION_INT", lat=0, lon=0, alt=0, hdg=0, vx=0, vy=0,
                    relative_alt=self.height * 1000),
            ]
        return super().recv_match()


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    monkeypatch.setattr(_svc, "MODE_CONFIRM_S", 0.6)
    monkeypatch.setattr(_svc, "MODE_RESEND_S", 0.15)


def fly(connect, aircraft, camera=None):
    worker = connect(aircraft, camera)
    deadline = time.monotonic() + 1
    while worker.vehicle.position_s is None and aircraft.landed and time.monotonic() < deadline:
        time.sleep(0.005)
    return worker


def press(mode, ago=0.0, clock=None):
    return TestClient(_svc.app).post("/mode", json={
        "mode": mode, "clock": clock or _svc.CLOCK_ID, "pressed_s": time.monotonic() - ago})


@pytest.mark.parametrize("mode", MODES)
def test_success_means_the_aircraft_reported_the_mode(connect, mode):
    aircraft = Flying()
    fly(connect, aircraft)
    reply = press(mode).json()
    assert reply["confirmed"] is True and reply["current"] == mode
    assert aircraft.commands == [MODES[mode]]


def test_a_refusal_is_not_a_success(connect):
    fly(connect, Flying(obey=False))
    reply = press("LAND").json()
    assert reply["confirmed"] is False and "refused" in reply["detail"]
    assert reply["current"] == "GUIDED"


def test_a_lost_command_is_sent_again(connect):
    aircraft = Flying(lose_commands=2)
    fly(connect, aircraft)
    assert press("RTL").json()["confirmed"] is True
    assert aircraft.commands == [6, 6, 6]


def test_no_report_is_not_a_success(connect):
    fly(connect, Flying(lose_commands=99))
    reply = press("LAND").json()
    assert reply["confirmed"] is False and "did not report" in reply["detail"]


def test_it_never_fights_the_pilot(connect):
    """If the RC transmitter changes the mode meanwhile, the command is not repeated."""
    aircraft = Flying(lose_commands=99)
    fly(connect, aircraft)
    threading.Timer(0.05, aircraft.set, [0]).start()
    reply = press("RTL").json()
    assert reply["confirmed"] is False and reply["current"] == "STABILIZE"
    assert aircraft.commands == [6]


def test_a_newer_button_wins(connect):
    aircraft = Flying(lose_commands=1)
    worker = fly(connect, aircraft)
    first = {}
    thread = threading.Thread(target=lambda: first.update(worker.change_mode("LOITER")))
    thread.start()
    time.sleep(0.05)
    assert press("LAND").json()["confirmed"] is True
    thread.join()
    assert first["confirmed"] is False and aircraft.commands == [5, 9]


def test_an_accepted_command_is_never_repeated(connect):
    """The pilot may take over before the next heartbeat, even back to the same mode."""
    aircraft = Flying(report=False)
    fly(connect, aircraft)
    reply = press("LAND").json()  # waits for four resend intervals
    assert reply["confirmed"] is False and aircraft.commands == [9]


def test_an_answer_to_an_earlier_button_does_not_count(connect):
    """Pause is accepted, Land just after it is lost: Land must be sent again."""
    aircraft = Flying(report=False)
    worker = fly(connect, aircraft)
    thread = threading.Thread(target=worker.change_mode, args=("LOITER",))
    thread.start()
    time.sleep(0.05)
    aircraft.lose_commands = 1
    aircraft.report = True
    assert press("LAND").json()["confirmed"] is True
    thread.join()
    assert aircraft.commands == [5, 9, 9]


def test_the_pilot_is_noticed_while_an_upload_reads_the_link(connect):
    aircraft = Flying(armed=False, report=False)
    worker = fly(connect, aircraft)
    reply = {}
    with worker.exclusive_link() as link:
        thread = threading.Thread(target=lambda: reply.update(worker.change_mode("RTL")))
        thread.start()
        time.sleep(0.05)
        aircraft.set(0)  # the pilot takes over
        while thread.is_alive():
            if msg := link.recv_match():
                worker._hear(link, msg)  # pymavlink calls this for every message
    assert reply["current"] == "STABILIZE" and not reply["confirmed"]
    assert aircraft.commands == [6]


def test_every_real_link_reports_to_the_flight_buttons(monkeypatch):
    from pymavlink import mavutil

    link = SimpleNamespace(write=lambda data: None, message_hooks=[])
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *a, **k: link)
    worker = _svc.CaptureWorker(PiCamera())
    assert worker._connect() is link and link.message_hooks == [worker._hear]


# -- buttons held up by the WiFi -----------------------------------------------


@pytest.mark.parametrize("mode", MODES)
def test_a_button_that_arrives_late_is_refused(connect, mode):
    aircraft = Flying()
    fly(connect, aircraft)
    reply = press(mode, ago=6)
    assert reply.status_code == 409 and "late" in reply.json()["detail"]
    assert aircraft.commands == []


def test_an_older_button_cannot_follow_a_newer_one(connect):
    """Resume is held up, Land is pressed and arrives first."""
    aircraft = Flying()
    fly(connect, aircraft)
    assert press("LAND").json()["confirmed"] is True
    reply = press("AUTO", ago=2)
    assert reply.status_code == 409 and "newer" in reply.json()["detail"]
    assert aircraft.commands == [9]


def test_a_button_timed_by_an_earlier_run_of_the_service_is_refused(connect):
    aircraft = Flying()
    fly(connect, aircraft)
    assert press("AUTO", clock="earlier").status_code == 412 and aircraft.commands == []


@pytest.fixture()
def laptop(monkeypatch):
    """The laptop's client, talking to the service with a clock 1000 s ahead of it."""
    from gcs import offload

    http, ahead, sent = TestClient(_svc.app), 1000.0, []
    real = time.monotonic
    laptop_time = SimpleNamespace(monotonic=lambda: real() - ahead, sleep=time.sleep)
    monkeypatch.setattr(offload, "time", laptop_time)
    monkeypatch.setattr(offload, "_pi_clocks", {})

    def read(self, request):
        path = request.full_url.removeprefix(self.base_url)
        sent.append(path)
        reply = http.request(request.get_method(), path, content=request.data,
                             headers=dict(request.headers))
        if reply.status_code != 200:
            error = offload.CompanionError(reply.json()["detail"])
            error.status = reply.status_code
            raise error
        return reply.json()

    monkeypatch.setattr(offload.CompanionClient, "_read_json", read)
    client = offload.CompanionClient("http://pi:8001")
    client.sent = sent
    return client


def test_the_laptop_times_buttons_by_the_pi(connect, laptop):
    fly(connect, Flying())
    assert laptop.set_mode("LAND")["confirmed"] is True
    laptop.status()
    laptop.sent.clear()
    assert laptop.set_mode("RTL")["confirmed"] is True
    assert laptop.sent == ["/mode"], "nothing may hold up a button once the clock is known"


def test_a_button_still_works_after_the_service_restarts(connect, laptop, monkeypatch):
    aircraft = Flying()
    fly(connect, aircraft)
    laptop.status()
    monkeypatch.setattr(_svc, "CLOCK_ID", uuid.uuid4().hex)
    assert laptop.set_mode("LAND")["confirmed"] is True and aircraft.commands == [9]


def test_no_link_is_an_error(connect):
    worker = fly(connect, Flying())
    worker._drop_link("unplugged")
    assert press("LAND").status_code == 502


# -- nothing may hold it up ----------------------------------------------------


def test_it_is_sent_while_an_upload_holds_the_link(connect):
    aircraft = Flying(armed=False)
    worker = fly(connect, aircraft)
    with worker.exclusive_link():
        thread = threading.Thread(target=worker.change_mode, args=("LAND",))
        thread.start()
        time.sleep(0.1)
        assert aircraft.commands[:1] == [9]
    thread.join()


def test_a_frozen_camera_does_not_delay_it_and_no_trigger_is_missed(connect):
    release = threading.Event()

    class Frozen(PiCamera):
        def capture(self, path):
            release.wait(10)

    aircraft = Flying(lose_commands=2)
    worker = fly(connect, aircraft, Frozen())
    deadline = time.monotonic() + 1
    while worker.session is None and time.monotonic() < deadline:
        time.sleep(0.005)

    def trigger(n):
        aircraft.inbox.append(Msg(
            kind="CAMERA_FEEDBACK", lat=0, lng=0, alt_msl=0, alt_rel=0, yaw=0, roll=0, pitch=0, img_idx=n,
        ))

    trigger(1)
    time.sleep(0.1)  # the camera is now stuck on this one
    for n in range(2, 7):
        threading.Timer(0.04 * n, trigger, [n]).start()
    started = time.monotonic()
    worker_reply = press("LAND").json()
    assert worker_reply["confirmed"] is True and time.monotonic() - started < 0.6
    time.sleep(0.3)
    assert worker.session.stats.triggers == 6
    release.set()


def test_two_threads_cannot_mix_their_messages_on_the_wire():
    wire, busy = [], []

    def write(data):
        busy.append(1)
        assert len(busy) == 1
        time.sleep(0.002)
        wire.append(data)
        busy.pop()

    link = SimpleNamespace(write=write)
    _svc._one_write_at_a_time(link)
    threads = [threading.Thread(target=link.write, args=(n,)) for n in range(20)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert sorted(wire) == list(range(20))


# -- Resume only in the air ----------------------------------------------------


@pytest.mark.parametrize("state, why", [
    ({"armed": False}, "not armed"),
    ({"landed": ON_GROUND}, "on the ground"),
    ({"landed": 0}, "not said whether"),
    ({"landed": None}, "not said whether"),
    ({"height": 0.4}, "only 0.4 m"),
], ids=str)
def test_auto_is_never_sent_from_the_ground(connect, state, why):
    aircraft = Flying(**state)
    fly(connect, aircraft)
    reply = press("AUTO")
    assert reply.status_code == 409 and why in reply.json()["detail"]
    assert "transmitter" in reply.json()["detail"] and aircraft.commands == []


def test_auto_is_not_repeated_after_landing(connect):
    aircraft = Flying(lose_commands=99)
    fly(connect, aircraft)
    threading.Timer(0.05, setattr, [aircraft, "landed", ON_GROUND]).start()
    assert press("AUTO").json()["confirmed"] is False
    assert aircraft.commands == [3]


@pytest.mark.parametrize("landed", [IN_AIR, TAKING_OFF, LANDING])
def test_old_reports_do_not_count_as_flying(landed):
    state = VehicleState()
    for msg in (heartbeat(True), Msg(kind="EXTENDED_SYS_STATE", landed_state=landed),
                Msg(kind="GLOBAL_POSITION_INT", lat=0, lon=0, alt=0, hdg=0, relative_alt=30000)):
        apply_message(state, msg)
    now = time.monotonic()
    assert not_airborne_because(state, now) is None
    for field in ("last_heartbeat_s", "landed_state_s", "position_s"):
        old, value = getattr(state, field), now - 10
        setattr(state, field, value)
        assert not_airborne_because(state, now), field
        setattr(state, field, old)


# -- arming, and the preview ---------------------------------------------------


@pytest.mark.parametrize("body", [{"arm": True}, {"arm": False}, {"arm": False, "force": True}, {}])
def test_the_pi_refuses_to_arm_or_disarm(connect, body):
    aircraft = Flying()
    fly(connect, aircraft)
    reply = TestClient(_svc.app).post("/arm", json=body)
    assert reply.status_code == 403 and "transmitter" in reply.json()["detail"]
    assert aircraft.commands == []
    source = inspect.getsource(_svc)
    assert "21196" not in source and "COMPONENT_ARM_DISARM" not in source


def test_the_preview_gives_way_to_photos(connect):
    aircraft = Aircraft()
    worker = connect(aircraft)
    get = lambda: TestClient(_svc.app).get("/preview").status_code  # noqa: E731
    assert get() == 200
    worker._handle_photos(Msg(
        kind="CAMERA_FEEDBACK", lat=0, lng=0, alt_msl=0, alt_rel=0, yaw=0, roll=0, pitch=0, img_idx=1))
    assert get() == 503  # a walk test: not armed, but another trigger may be coming
    assert worker.photos.flush(5)
    worker._last_trigger_s -= 60
    assert get() == 200
    worker.begin_session("by-hand", 5.0)
    assert get() == 503
    worker.end_session(5)
    aircraft.beats = [heartbeat(True)]
    deadline = time.monotonic() + 1
    while not worker.vehicle.armed and time.monotonic() < deadline:
        time.sleep(0.005)
    assert get() == 503
