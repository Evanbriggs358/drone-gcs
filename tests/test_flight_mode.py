"""Pause, Resume, Return and Land, against a stand-in aircraft that can misbehave."""

from __future__ import annotations

import inspect
import threading
import uuid
import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from gcs.link.state import (
    VehicleState, apply_message, not_airborne_because, throttle_position,
)
from tests.test_preflight_service import (  # noqa: F401 — connect is a fixture
    Aircraft, Msg, PiCamera, _svc, connect, heartbeat,
)

MODES = {"AUTO": 3, "LOITER": 5, "RTL": 6, "LAND": 9, "BRAKE": 17}
#: ArduCopter's own commands for these two: NAV_RETURN_TO_LAUNCH and NAV_LAND.
OWN_COMMAND = {20: 6, 21: 9}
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
        assert component == 1
        if (command, flag) == (512, 148):
            return  # asking which board it is changes nothing
        if command in OWN_COMMAND:
            mode = OWN_COMMAND[command]
        else:
            assert (command, flag) == (176, 1), "only mode changes may be sent"
            assert mode not in OWN_COMMAND.values(), "Land and Return have their own commands"
        self.commands.append(mode)
        if self.lose_commands:
            self.lose_commands -= 1
        elif self.obey:
            self.inbox.insert(0, Msg(kind="COMMAND_ACK", command=command, result=0))
            if self.report:
                self.set(mode)
        else:
            self.inbox.append(Msg(kind="COMMAND_ACK", command=command, result=4))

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


def test_a_refused_pause_says_so_and_changes_nothing(connect):
    aircraft = Flying(obey=False)
    aircraft.set(3)
    fly(connect, aircraft)
    reply = press("BRAKE").json()
    assert (reply["confirmed"], reply["current"]) == (False, "AUTO")
    assert "refused" in reply["detail"] and aircraft.commands == [17]


@pytest.mark.parametrize("then", ["AUTO", "RTL", "LAND"])
def test_a_pause_can_be_followed_by_anything(connect, then):
    aircraft = Flying()
    fly(connect, aircraft)
    for mode in ("BRAKE", then):
        assert press(mode).json()["confirmed"] is True
    assert aircraft.commands == [17, MODES[then]]


@pytest.mark.parametrize("mode", [5, 0], ids=["Loiter", "Stabilize"])
def test_the_pilot_takes_over_from_a_pause(connect, mode):
    """With the mode switch. Nothing here may put it back."""
    aircraft = Flying()
    worker = fly(connect, aircraft)
    assert press("BRAKE").json()["confirmed"] is True
    aircraft.set(mode)
    until(lambda: worker.vehicle.mode != "BRAKE")
    time.sleep(0.4)
    assert aircraft.commands == [17] and aircraft.beats[0].custom_mode == mode


def test_the_pilot_takes_over_while_a_pause_is_still_being_sent(connect):
    aircraft = Flying(lose_commands=99)
    fly(connect, aircraft)
    threading.Timer(0.05, aircraft.set, [5]).start()
    assert press("BRAKE").json()["confirmed"] is False
    assert aircraft.commands == [17]


def test_a_lost_command_is_sent_again(connect):
    aircraft = Flying(lose_commands=2)
    fly(connect, aircraft)
    assert press("RTL").json()["confirmed"] is True
    assert aircraft.commands == [6, 6, 6]


def test_no_report_is_not_a_success(connect):
    fly(connect, Flying(lose_commands=99))
    reply = press("BRAKE").json()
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
    thread = threading.Thread(target=lambda: first.update(worker.change_mode("BRAKE")))
    thread.start()
    time.sleep(0.05)
    assert press("LAND").json()["confirmed"] is True
    thread.join()
    assert first["confirmed"] is False and aircraft.commands == [17, 9]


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
    thread = threading.Thread(target=worker.change_mode, args=("BRAKE",))
    thread.start()
    time.sleep(0.05)
    aircraft.lose_commands = 1
    aircraft.report = True
    assert press("LAND").json()["confirmed"] is True
    thread.join()
    assert aircraft.commands == [17, 9, 9]


# -- Land and Return: kept up until confirmed, and ahead of Pause and Resume ----


def until(test, seconds=3.0):
    deadline = time.monotonic() + seconds
    while not test() and time.monotonic() < deadline:
        time.sleep(0.005)
    assert test()


@pytest.mark.parametrize("mode", ["LAND", "RTL"])
def test_it_is_repeated_for_as_long_as_it_takes(connect, mode):
    """Eight are lost, which is twice as long as the page waits for one answer."""
    aircraft = Flying(lose_commands=8)
    worker = fly(connect, aircraft)
    reply = press(mode).json()
    assert reply["confirmed"] is False and reply["sending"] is True
    until(lambda: worker.vehicle.mode == mode)
    until(lambda: worker._urgent.state == "confirmed")
    assert aircraft.commands == [MODES[mode]] * 9
    time.sleep(0.4)
    assert len(aircraft.commands) == 9, "and no longer once it is confirmed"


def test_a_refusal_is_tried_again(connect):
    aircraft = Flying(obey=False)
    fly(connect, aircraft)
    threading.Timer(0.3, setattr, [aircraft, "obey", True]).start()
    assert press("RTL").json()["confirmed"] is True and len(aircraft.commands) >= 3


@pytest.mark.parametrize("other", ["BRAKE", "AUTO"])
@pytest.mark.parametrize("urgent", ["LAND", "RTL"])
def test_pause_and_resume_cannot_replace_it(connect, urgent, other):
    aircraft = Flying(lose_commands=99)
    worker = fly(connect, aircraft)
    press(urgent)
    reply = press(other)
    assert reply.status_code == 409 and "still being sent" in reply.json()["detail"]
    aircraft.lose_commands = 0
    until(lambda: worker._urgent.state == "confirmed")
    assert set(aircraft.commands) == {MODES[urgent]}


def test_a_refused_resume_does_not_end_a_lost_land(connect):
    aircraft = Flying(lose_commands=99, landed=ON_GROUND)
    worker = fly(connect, aircraft)
    press("LAND")
    assert press("AUTO").status_code == 409
    aircraft.lose_commands = 0
    until(lambda: worker._urgent.state == "confirmed")


@pytest.mark.parametrize("other", ["BRAKE", "AUTO"])
def test_it_wins_even_if_it_arrives_after_a_newer_pause(connect, other):
    aircraft = Flying()
    fly(connect, aircraft)._started_s -= 100
    assert press(other).json()["confirmed"] is True
    assert press("LAND", ago=1).json()["confirmed"] is True
    assert aircraft.commands == [MODES[other], 9]


def test_a_pause_pressed_before_it_was_confirmed_is_too_late(connect):
    fly(connect, Flying(lose_commands=2))
    pressed = time.monotonic()
    assert press("RTL").json()["confirmed"] is True
    paused = pressed + 0.1  # after the Return, but while it was still being sent
    assert press("BRAKE", ago=time.monotonic() - paused).status_code == 409


def test_a_pause_cannot_slip_out_just_behind_it(connect):
    """Land is pressed in the instant between Pause deciding to send and sending."""
    aircraft = Flying()
    worker = fly(connect, aircraft)
    real, entered = worker._mode_lock, []

    class Lock:
        def __enter__(self):
            real.acquire()
            entered.append(1)
            if len(entered) == 2:
                worker._mode_commands += 1

        def __exit__(self, *_):
            real.release()

    worker._mode_lock = Lock()
    assert worker.change_mode("BRAKE")["confirmed"] is False and aircraft.commands == []


def test_an_older_return_cannot_replace_a_newer_land(connect):
    aircraft = Flying()
    fly(connect, aircraft)._started_s -= 100
    assert press("LAND").json()["confirmed"] is True
    assert press("RTL", ago=1).status_code == 409 and aircraft.commands == [9]


def test_what_was_heard_before_it_was_sent_confirms_nothing(connect):
    aircraft = Flying(lose_commands=99)
    worker = fly(connect, aircraft)
    aircraft.set(9)
    until(lambda: worker.vehicle.mode == "LAND")
    aircraft.silent = True
    time.sleep(0.05)
    assert press("LAND").json()["confirmed"] is False


def test_the_pilot_can_go_back_to_the_same_mode_after_it_was_accepted(connect):
    aircraft = Flying(report=False)  # still says GUIDED after accepting
    worker = fly(connect, aircraft)
    assert "accepted" in press("LAND").json()["detail"]
    assert worker._urgent.state == "stopped" and aircraft.commands == [9]


def test_one_held_up_never_reaches_the_next_flight(connect):
    aircraft = Flying()
    worker = fly(connect, aircraft)
    worker._started_s -= 100
    pressed = time.monotonic()
    for armed in (False, True):
        aircraft.armed = armed
        aircraft.set(4)
        until(lambda: worker.vehicle.armed is armed)
    reply = press("LAND", ago=time.monotonic() - pressed)
    assert reply.status_code == 409 and "disarmed" in reply.json()["detail"]
    assert aircraft.commands == []


def test_one_being_sent_ends_when_the_drone_disarms(connect):
    aircraft = Flying(lose_commands=99)
    worker = fly(connect, aircraft)
    press("LAND")
    for armed in (False, True):
        aircraft.armed = armed
        aircraft.set(4)
        until(lambda: worker.vehicle.armed is armed)
    aircraft.lose_commands = 0
    time.sleep(0.4)
    assert worker._urgent.state == "stopped" and worker.vehicle.mode == "GUIDED"


def test_one_being_sent_ends_at_once_even_if_it_is_armed_again_quickly(connect):
    aircraft = Flying(lose_commands=99)
    worker = fly(connect, aircraft)
    threading.Thread(target=press, args=("LAND",), daemon=True).start()
    until(lambda: aircraft.commands)
    for armed in (False, True):  # sooner than the check for never having been armed
        aircraft.armed = armed
        aircraft.set(4)
        until(lambda: worker.vehicle.armed is armed)
    until(lambda: worker._urgent.state == "stopped", 0.2)
    assert "disarmed" in worker._urgent.problem


def test_nothing_is_sent_again_once_it_was_accepted(connect):
    """Its next report may already show what the pilot chose after that."""
    aircraft = Flying(report=False)
    fly(connect, aircraft)
    aircraft.silent = True
    assert press("LAND").json()["confirmed"] is False
    assert aircraft.commands == [9]


def test_a_pause_reported_very_late_does_not_look_like_the_pilot(connect):
    aircraft = Flying(report=False)
    worker = fly(connect, aircraft)
    worker.change_mode("BRAKE")
    aircraft.silent, aircraft.lose_commands = True, 99
    worker._heartbeat_seen_s -= 5
    worker._modes_sent = [(when - 4, mode) for when, mode in worker._modes_sent]
    assert press("LAND").json()["sending"] is True
    aircraft.set(17)
    aircraft.report, aircraft.silent, aircraft.lose_commands = True, False, 0
    until(lambda: worker._urgent.state == "confirmed")


def test_the_status_shows_it_to_a_page_that_was_reloaded(connect):
    fly(connect, Flying(lose_commands=99))
    press("LAND")
    urgent = TestClient(_svc.app).get("/status").json()["urgent"]
    assert (urgent["label"], urgent["state"]) == ("Land", "sending")


def test_a_return_can_be_paused_once_it_is_confirmed(connect):
    """There may be something in the way of the flight home."""
    fly(connect, Flying())
    assert press("RTL").json()["confirmed"] is True
    assert press("BRAKE").json()["confirmed"] is True


def test_pause_taking_effect_late_does_not_look_like_the_pilot(connect):
    aircraft = Flying(report=False)
    worker = fly(connect, aircraft)
    thread = threading.Thread(target=worker.change_mode, args=("BRAKE",))
    thread.start()
    time.sleep(0.05)
    aircraft.lose_commands = 3
    threading.Timer(0.1, aircraft.set, [17]).start()  # only now does it report the pause
    aircraft.report = True
    assert press("LAND").json()["confirmed"] is True
    thread.join()


@pytest.mark.parametrize("first, then", [("RTL", "LAND"), ("LAND", "RTL")])
def test_land_and_return_replace_each_other(connect, first, then):
    aircraft = Flying(lose_commands=99)
    worker = fly(connect, aircraft)
    press(first)
    aircraft.lose_commands = 0
    assert press(then).json()["confirmed"] is True
    time.sleep(0.4)
    assert aircraft.commands[-1] == MODES[then] and worker.vehicle.mode == then


def test_the_pilot_still_beats_it(connect):
    """However long it has been going, the transmitter ends it."""
    aircraft = Flying(lose_commands=99)
    worker = fly(connect, aircraft)
    assert press("LAND").json()["sending"] is True
    aircraft.set(0)
    until(lambda: worker._urgent.state == "stopped")
    sent = len(aircraft.commands)
    time.sleep(0.4)
    assert len(aircraft.commands) == sent


def test_one_held_up_by_the_wifi_still_goes(connect):
    aircraft = Flying()
    worker = fly(connect, aircraft)
    worker._started_s -= 100
    assert press("LAND", ago=60).json()["confirmed"] is True and aircraft.commands == [9]


def test_one_held_up_does_not_undo_what_the_pilot_did_since(connect):
    aircraft = Flying()
    worker = fly(connect, aircraft)
    worker._started_s -= 100
    until(lambda: worker.vehicle.mode == "GUIDED")
    aircraft.set(0)
    until(lambda: worker.vehicle.mode == "STABILIZE")
    reply = press("LAND", ago=60)
    assert reply.status_code == 409 and "STABILIZE" in reply.json()["detail"]
    assert aircraft.commands == []


def test_one_from_before_the_service_started_is_refused(connect):
    aircraft = Flying()
    fly(connect, aircraft)
    reply = press("LAND", ago=60)
    assert reply.status_code == 409 and "restarted" in reply.json()["detail"]
    assert aircraft.commands == []


def test_asking_again_about_the_same_press_never_starts_another(connect):
    aircraft = Flying()
    worker = fly(connect, aircraft)

    def ask():
        return TestClient(_svc.app).post("/mode", json={
            "mode": "LAND", "clock": _svc.CLOCK_ID, "pressed_s": pressed, "press": "abc"})

    pressed = time.monotonic()
    assert ask().json()["confirmed"] is True
    aircraft.set(0)  # the pilot takes over, and the page's first answer was lost
    until(lambda: worker.vehicle.mode == "STABILIZE")
    ask()
    assert aircraft.commands == [9]


def test_it_survives_losing_the_flight_controller(connect):
    aircraft = Flying(lose_commands=99)
    worker = fly(connect, aircraft)
    press("RTL")
    worker.link_status.connected = False
    time.sleep(0.3)
    sent = len(aircraft.commands)
    aircraft.lose_commands, worker.link_status.connected = 0, True
    until(lambda: worker._urgent.state == "confirmed")
    assert len(aircraft.commands) == sent + 1


def test_it_does_not_wait_for_ever_on_a_disarmed_drone(connect):
    aircraft = Flying(armed=False, lose_commands=99)
    worker = fly(connect, aircraft)
    press("LAND")
    until(lambda: worker._urgent.state == "stopped")
    assert "not armed" in worker._urgent.problem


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
    assert worker._connect() is link and worker._hear in link.message_hooks


# -- buttons held up by the WiFi -----------------------------------------------


@pytest.mark.parametrize("mode", ["AUTO", "BRAKE"])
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
    assert press("BRAKE").status_code == 502
    reply = press("LAND").json()  # this one is kept until the link is back
    assert reply["sending"] is True and "no link" in reply["detail"]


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
        def capture(self):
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


# -- where the throttle stick is -----------------------------------------------

STICK = {"RC3_MIN": 1000, "RC3_MAX": 2000, "RC3_DZ": 30, "THR_DZ": 100, "RC3_REVERSED": 0}


@pytest.mark.parametrize("pwm, settings, where", [
    (1000, {}, "low"), (1402, {}, "low"), (1404, {}, "centred"), (1500, {}, "centred"),
    (1596, {}, "centred"), (1598, {}, "high"), (1000, {"RC3_REVERSED": 1}, "high"),
    (1500, {"RC3_MIN": 1200}, "low"), (0, {}, "unknown"), (65535, {}, "unknown"),
    (1500, {"THR_DZ": None}, "unknown"),
], ids=str)
def test_the_throttle_is_judged_as_arducopter_judges_it(pwm, settings, where):
    state = VehicleState()
    apply_message(state, Msg(kind="RC_CHANNELS", chan3_raw=pwm))
    assert throttle_position(state, {**STICK, **settings}) == where
    assert throttle_position(state, STICK, time.monotonic() + 10) == "unknown"


def test_the_pi_reports_the_throttle_without_being_asked(connect):
    """Also after a restart in the air, when nobody will run the pre-flight checks."""
    aircraft = Flying()
    aircraft.settings.update(STICK)
    worker = fly(connect, aircraft)
    until(lambda: all(name in worker._params for name in STICK))
    aircraft.inbox.append(Msg(kind="RC_CHANNELS", chan3_raw=1000))
    until(lambda: worker.throttle == "low")
    vehicle = TestClient(_svc.app).get("/status").json()["vehicle"]
    assert vehicle["throttle"] == "low" and vehicle["airborne"] is True
