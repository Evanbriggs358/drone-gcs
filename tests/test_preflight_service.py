"""The pre-flight endpoint against a stand-in aircraft: each check must be able to fail."""

from __future__ import annotations

import dataclasses
import importlib
import io
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient
from PIL import Image
from pymavlink import mavutil
from pymavlink.generator.mavcrc import x25crc

from gcs.companion.camera import FakeCamera
from gcs.companion.camera_guard import GuardedCamera
from gcs.link.param_error import ParamError, parse_param_error

_svc = importlib.import_module("gcs.companion.service")

PLAN = {
    "waypoints": [[47.6, -122.3], [47.601, -122.3], [47.601, -122.301], [47.6, -122.301]],
    "altitude_m": 40, "trigger_distance_m": 12, "ground_speed_ms": 6.5, "home": [47.6, -122.3],
}
SETTINGS = {
    "CAM1_TYPE": 1, "SERVO9_FUNCTION": 10, "AUTO_OPTIONS": 2, "CAM_AUTO_ONLY": 1,
    "FENCE_ENABLE": 1,
    "RTL_ALT_M": 30, "FENCE_ALT_MAX": 70, "WP_ACC": 2.5, "WP_RADIUS_M": 2,
}


class Msg(SimpleNamespace):
    def get_type(self):
        return self.kind

    def get_srcSystem(self):
        return getattr(self, "system", 1)

    def get_srcComponent(self):
        return getattr(self, "component", 1)


def heartbeat(armed=False, **kw):
    return Msg(kind="HEARTBEAT", **{"type": 2, "base_mode": 128 if armed else 0,
                                    "custom_mode": 5, **kw})


def items(**changes):
    return _svc._build_items(_svc.MissionRequest(**{**PLAN, **changes}))


class Aircraft:
    """Answers reads. Any attempt to write to it is an error."""

    def __init__(self, mission=(), lose=0, simulator=False, silent=False, board=None, **settings):
        self.mav, self.target_system = self, 0
        self.message_hooks = []
        self.settings = {**SETTINGS, **settings}
        if simulator:
            self.settings["SIM_SPEEDUP"] = 1
        #: Reply to a request for a parameter this aircraft does not have.
        self.no_such_param = lambda name: None
        self.board, self.board_component, self.asked = board, 1, 0
        self.mission, self.lose, self.silent = list(mission), lose, silent
        self.inbox, self.beats, self.closed, self.next_beat = [], [heartbeat()], False, 0.0

    def __getattr__(self, name):
        raise AssertionError(f"only reads are allowed, not {name}")

    def _answer(self, msg):
        if self.lose:
            self.lose -= 1
        else:
            self.inbox.append(msg)

    def command_long_send(self, _s, _c, command, _n, message, *_):
        assert (command, message) == (512, 148), "only asking for the board is allowed"
        if self.board is not None:
            self._answer(Msg(kind="AUTOPILOT_VERSION", board_version=self.board << 16,
                             component=self.board_component))

    def param_request_read_send(self, _s, _c, name, _i):
        name = name.decode()
        self.asked += name == "SIM_SPEEDUP"
        if name in self.settings:
            self._answer(Msg(kind="PARAM_VALUE", param_id=name, param_value=self.settings[name]))
        elif reply := self.no_such_param(name):
            self._answer(reply)

    def mission_request_list_send(self, *_):
        self._answer(Msg(kind="MISSION_COUNT", count=len(self.mission), mission_type=0))

    def mission_request_int_send(self, _s, _c, seq, _type):
        self._answer(Msg(kind="MISSION_ITEM_INT", mission_type=0, **vars(self.mission[seq])))

    def wait_heartbeat(self, timeout=None):
        time.sleep(0.001)
        return None if self.silent else self.beats[0]

    def recv_match(self, **_):
        time.sleep(0.001)
        if time.monotonic() > self.next_beat and not self.silent:
            self.next_beat = time.monotonic() + 0.05
            return self.beats[0]
        return self.inbox.pop(0) if self.inbox else None

    def close(self):
        self.closed = True


class PiCamera(FakeCamera):
    """Not a FakeCamera by name, so it counts as a real one."""

    def __init__(self, colour=None, damage=False, error=None):
        super().__init__()
        self.colour, self.damage, self.error = colour, damage, error

    def capture(self):
        if self.error:
            raise RuntimeError(self.error)
        photo = super().capture()
        if self.colour is not None:
            stream = io.BytesIO()
            Image.new("RGB", (640, 480), (self.colour,) * 3).save(stream, "JPEG")
            photo = replace(photo, jpeg=stream.getvalue())
        return replace(photo, jpeg=photo.jpeg[:2000]) if self.damage else photo


@pytest.fixture()
def connect(tmp_path, monkeypatch):
    workers = []

    def start(aircraft, camera=None):
        worker = _svc.CaptureWorker(camera or PiCamera())
        workers.append(worker)
        monkeypatch.setattr(_svc, "worker", worker)
        monkeypatch.setattr(_svc, "PHOTO_ROOT", tmp_path)
        monkeypatch.setattr(_svc, "SIMULATOR_ANSWER_S", 0.1)
        monkeypatch.setattr(_svc, "ASK_IF_SIMULATOR_EVERY_S", 0.02)
        monkeypatch.setattr(worker, "_connect", lambda: aircraft)
        monkeypatch.setattr(worker.telemetry, "update", lambda link: None)
        worker.start()
        deadline = time.monotonic() + 1
        while not worker.vehicle.connected and time.monotonic() < deadline:
            time.sleep(0.005)
        return worker

    yield start
    for worker in workers:
        worker._stop.set()


def run(plan=PLAN):
    body = TestClient(_svc.app).post("/preflight", json={"plan": plan}).json()
    return {c["name"]: c for c in body["checks"]}


# -- link ----------------------------------------------------------------------


def test_a_silent_flight_controller_is_not_connected(connect, monkeypatch):
    monkeypatch.setattr(_svc, "FIRST_HEARTBEAT_S", 0.05)
    aircraft = Aircraft(silent=True)
    worker = connect(aircraft)
    assert not worker.link_status.connected and aircraft.closed
    check = run()["Companion computer"]
    assert not check["passed"] and "no heartbeat" in check["detail"]


@pytest.mark.parametrize("other", [{"component": 154, "type": 26}, {"component": 1, "type": 6}])
def test_only_the_autopilot_counts_as_the_link(connect, monkeypatch, other):
    """A gimbal or another ground station can be heard on the same wire."""
    monkeypatch.setattr(_svc, "FIRST_HEARTBEAT_S", 0.05)
    aircraft = Aircraft()
    aircraft.beats = [heartbeat(**other)]
    assert not connect(aircraft).link_status.connected


def test_the_link_drops_when_only_a_gimbal_is_still_talking(connect, monkeypatch):
    monkeypatch.setattr(_svc, "SILENT_LINK_S", 0.15)
    aircraft = Aircraft()
    worker = connect(aircraft)
    assert worker.link_status.connected
    aircraft.beats = [heartbeat(component=154, type=30)]
    deadline = time.monotonic() + 2
    while worker.link_status.connected and time.monotonic() < deadline:
        time.sleep(0.01)
    assert not worker.link_status.connected and "nothing heard" in worker.link_status.error


def test_a_gimbal_cannot_make_an_armed_aircraft_look_disarmed(connect):
    aircraft = Aircraft()
    aircraft.beats = [heartbeat(armed=True)]
    worker = connect(aircraft)
    aircraft.beats = [heartbeat(component=154, type=30)]
    time.sleep(0.2)
    assert worker.vehicle.armed


# -- mission -------------------------------------------------------------------


def test_the_uploaded_survey_passes_even_when_answers_go_missing(connect):
    connect(Aircraft(items(), lose=2))
    check = run()["Mission"]
    assert check["passed"] and check["detail"].startswith("4 waypoints on the aircraft")


@pytest.mark.parametrize("stored", [(), "home only"])
def test_a_plan_that_was_never_uploaded_is_not_loaded(connect, stored):
    connect(Aircraft(items()[:1] if stored else ()))
    check = run()["Mission"]
    assert check["blocking"] and "No mission on the aircraft" in check["detail"]


@pytest.mark.parametrize("change", [
    {"ground_speed_ms": 8}, {"altitude_m": 60}, {"trigger_distance_m": 20},
    {"waypoints": [[48.6, -122.3], *PLAN["waypoints"][1:]]},
])
def test_a_different_mission_on_the_aircraft_blocks(connect, change):
    connect(Aircraft(items(**change)))
    check = run()["Mission"]
    assert check["blocking"] and "is not this survey" in check["detail"]


def test_the_same_numbers_with_another_altitude_reference_block(connect):
    # Frame 0 is above sea level instead of above launch.
    changed = [dataclasses.replace(item, frame=0) for item in items()]
    connect(Aircraft(changed))
    assert "altitude reference" in run()["Mission"]["detail"]


def test_an_impossible_plan_is_not_blamed_on_the_link(connect):
    connect(Aircraft(items()))
    assert "This plan" in run({**PLAN, "waypoints": []})["Mission"]["detail"]


def test_fence_items_are_not_mistaken_for_the_mission(connect):
    aircraft = Aircraft(items())
    worker = connect(aircraft)
    worker._mission_replies = {}
    aircraft.inbox += [Msg(kind="MISSION_COUNT", count=9, mission_type=1),
                       Msg(kind="MISSION_COUNT", count=8, mission_type=0, component=154)]
    time.sleep(0.1)
    assert worker._mission_replies == {}


def test_an_unreadable_mission_blocks(connect, monkeypatch):
    worker = connect(Aircraft(items(), lose=999))
    real = worker.read_mission
    monkeypatch.setattr(worker, "read_mission", lambda: real(stall_s=0.05))
    monkeypatch.setattr(worker, "read_params", lambda names, timeout_s=0: dict.fromkeys(names))
    assert "could not be read" in run()["Mission"]["detail"]


def test_with_no_plan_open_the_last_upload_is_compared(connect):
    worker = connect(Aircraft(items()))
    assert run(plan=None)["Mission"]["blocking"]
    _svc._remember_plan(_svc.MissionRequest(**PLAN))
    check = run(plan=None)["Mission"]
    assert check["passed"] and "last survey uploaded" in check["detail"]
    worker.survey_plan.pop("ground_speed_ms")  # saved by an older version
    assert "no survey to compare" in run(plan=None)["Mission"]["detail"]


# -- camera --------------------------------------------------------------------


def test_a_working_camera_passes_and_leaves_nothing_behind(connect, tmp_path):
    camera = PiCamera()
    connect(Aircraft(), camera)
    checks = run()
    assert checks["Camera"]["passed"] and "Test photo" not in checks
    assert camera.captures == 1 and list(tmp_path.iterdir()) == []


@pytest.mark.parametrize("camera", [PiCamera(damage=True), PiCamera(error="no cameras found")])
def test_a_camera_that_cannot_take_a_photo_blocks(connect, camera):
    connect(Aircraft(), camera)
    assert run()["Camera"]["blocking"]


@pytest.mark.parametrize("colour, look", [(0, "black"), (255, "white"), (120, "blank")])
def test_a_featureless_photo_warns(connect, colour, look):
    connect(Aircraft(), PiCamera(colour=colour))
    checks = run()
    assert checks["Camera"]["passed"]
    assert look in checks["Test photo"]["detail"] and not checks["Test photo"]["blocking"]


def test_a_simulated_camera_blocks_a_real_aircraft_even_behind_a_router(connect, monkeypatch):
    monkeypatch.setattr(_svc, "FC_ENDPOINT", "udp:127.0.0.1:14550")
    connect(Aircraft(), FakeCamera())
    check = run()["Camera"]
    assert check["blocking"] and "Simulated camera" in check["detail"]


def test_a_simulated_camera_is_fine_with_a_simulator(connect):
    connect(Aircraft(simulator=True), FakeCamera())
    assert run()["Camera"]["passed"]


def test_no_test_photo_is_taken_while_armed(connect):
    aircraft, camera = Aircraft(), PiCamera()
    aircraft.beats = [heartbeat(armed=True)]
    connect(aircraft, camera)
    checks = run()
    assert checks["Camera"]["blocking"] and checks["Mission"]["blocking"]
    assert camera.captures == 0
    assert "Return height" not in checks  # nothing was asked of the aircraft either


def test_a_camera_that_is_not_open_blocks(connect):
    worker = connect(Aircraft())
    release = threading.Event()
    worker.guard = GuardedCamera(None, lambda: release.wait(5) and FakeCamera())
    assert "not open" in run()["Camera"]["detail"]
    release.set()


# -- settings ------------------------------------------------------------------


def test_settings_come_from_the_aircraft(connect):
    connect(Aircraft(AUTO_OPTIONS=0, CAM1_TYPE=0))
    checks = run()
    assert checks["Camera trigger"]["blocking"]
    assert not checks["Automatic takeoff"]["passed"] and checks["Return height"]["passed"]


def test_a_setting_that_stops_answering_does_not_show_its_old_value(connect):
    aircraft = Aircraft()
    worker = connect(aircraft)
    assert worker.read_params(["RTL_ALT_M"]) == {"RTL_ALT_M": 30}
    del aircraft.settings["RTL_ALT_M"]
    assert worker.read_params(["RTL_ALT_M"], timeout_s=0.05) == {"RTL_ALT_M": None}


def test_a_busy_camera_blocks_and_says_so(connect):
    worker = connect(Aircraft())
    worker.guard._busy.acquire()
    assert "busy" in run()["Camera"]["detail"]


def test_a_test_photo_that_arrives_late_is_cleared_next_time(connect, tmp_path):
    import os

    late = tmp_path / "preflight_test_1.jpg"
    late.write_bytes(b"x")
    os.utime(late, (1, 1))
    connect(Aircraft())
    run()
    assert list(tmp_path.iterdir()) == []


# -- simulated or real ---------------------------------------------------------


#: What a flight controller really sends for a parameter it does not have, recorded
#: from ArduCopter answering a request for NO_SUCH_THING.
RECORDED = bytes.fromhex(
    "fd150000020101590100ffffff004e4f5f535543485f5448494e4700000001f494"
)


def param_error(name="SIM_SPEEDUP", error=1, system=1, component=1, damage=False):
    """The same reply about another parameter, decoded by the pymavlink in use."""
    frame = bytearray(RECORDED[:-2])
    frame[5], frame[6], frame[30] = system, component, error
    frame[14:30] = name.encode().ljust(16, b"\0")
    frame += x25crc(bytes(frame[1:]) + b"\xd1").crc.to_bytes(2, "little")
    if damage:
        frame[20] ^= 1
    return mavutil.mavlink.MAVLink(None).decode(frame)


def settle(worker, expected):
    deadline = time.monotonic() + 1
    while worker.aircraft != expected and time.monotonic() < deadline:
        time.sleep(0.005)
    return worker.aircraft


def shown(plan=PLAN):
    """What the page is told, by all three routes, and the pre-flight line about it."""
    client = TestClient(_svc.app)
    report = client.post("/preflight", json={"plan": plan}).json()
    told = {report["aircraft"], *(client.get(p).json()["aircraft"] for p in ("/health", "/status"))}
    assert len(told) == 1
    line = next(c for c in report["checks"] if c["name"] == "Real or simulated")
    return told.pop(), line


def test_the_installed_pymavlink_can_be_used_to_read_the_reply():
    """It does not know this message, so this proves that we can read it anyway."""
    msg = mavutil.mavlink.MAVLink(None).decode(bytearray(RECORDED))
    assert parse_param_error(msg) == ParamError(1, 1, "NO_SUCH_THING", 1)
    assert parse_param_error(param_error(name="SIXTEEN_LETTERS_")).name == "SIXTEEN_LETTERS_"
    assert parse_param_error(param_error(damage=True)) is None
    assert parse_param_error(heartbeat()) is None


@pytest.mark.parametrize("endpoint", ["/dev/serial0", "tcp:127.0.0.1:5760", "udp:0.0.0.0:14550"])
def test_real_only_after_it_says_the_parameter_does_not_exist(connect, monkeypatch, endpoint):
    monkeypatch.setattr(_svc, "FC_ENDPOINT", endpoint)
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    aircraft = Aircraft()
    aircraft.no_such_param = param_error
    assert settle(connect(aircraft), "real") == "real"  # without running pre-flight
    state, line = shown()
    assert state == "real" and line["passed"]
    assert _svc._simulated_reasons() == []


def test_the_drones_own_board_is_real(connect, monkeypatch):
    """The real one never answers the simulator question, only this one."""
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    aircraft = Aircraft(board=1149)
    assert settle(connect(aircraft), "real") == "real"
    state, line = shown()
    assert state == "real" and line["passed"]
    asked = aircraft.asked
    time.sleep(0.15)
    assert aircraft.asked == asked <= 2  # and it stops asking


@pytest.mark.parametrize("board, component", [(0, 1), (1048, 1), (1149, 154)])
def test_any_other_board_is_not_proof(connect, monkeypatch, board, component):
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    aircraft = Aircraft(board=board)
    aircraft.board_component = component
    connect(aircraft)
    assert shown()[0] == "unknown"


def test_a_simulator_that_claims_the_real_board_is_still_a_simulator(connect, monkeypatch):
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    worker = connect(Aircraft(board=1149, simulator=True))
    assert settle(worker, "simulator") == "simulator"


def test_it_gives_up_asking_until_preflight(connect, monkeypatch):
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    aircraft = Aircraft()
    worker = connect(aircraft)
    time.sleep(0.4)
    assert aircraft.asked == _svc.ASK_IF_SIMULATOR_TIMES
    assert worker.aircraft == "unknown"  # silence is still not proof
    aircraft.board = 1149
    assert shown()[0] == "real"


def test_a_silent_answer_is_unknown_and_warns(connect, monkeypatch):
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    connect(Aircraft())
    state, line = shown()
    assert state == "unknown"
    assert not line["passed"] and not line["blocking"] and "Unknown" in line["detail"]


@pytest.mark.parametrize("reply", [
    {"name": "WP_SPD"}, {"error": 3}, {"system": 2}, {"component": 154}, {"damage": True},
], ids=str)
def test_any_other_reply_is_still_unknown(connect, monkeypatch, reply):
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    aircraft = Aircraft()
    aircraft.no_such_param = lambda name: param_error(**{"name": name, **reply})
    connect(aircraft)
    assert shown()[0] == "unknown"


def test_the_answer_is_forgotten_when_the_link_drops(connect, monkeypatch):
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    aircraft = Aircraft()
    aircraft.no_such_param = param_error
    worker = connect(aircraft)
    assert settle(worker, "real") == "real"
    worker._drop_link("unplugged")
    assert worker.aircraft == "unknown"


@pytest.mark.parametrize("camera", [PiCamera, FakeCamera])
def test_a_simulator_is_labelled_by_its_own_answer(connect, monkeypatch, camera):
    """Including a real Pi pointed at a simulator, with the setting forgotten."""
    monkeypatch.setattr(_svc, "SIMULATOR", False)
    connect(Aircraft(simulator=True), camera())
    state, line = shown()
    assert state == "simulator"
    assert not line["passed"] and "Simulated" in line["detail"]
    assert "the flight controller is a simulator, not an aircraft" in _svc._simulated_reasons()


def test_a_simulator_is_labelled_by_the_setting(connect, monkeypatch):
    monkeypatch.setattr(_svc, "SIMULATOR", True)
    connect(Aircraft())
    assert shown()[0] == "simulator"


def test_the_address_announced_is_one_others_can_reach(monkeypatch):
    import ifaddr

    adapters = [SimpleNamespace(ips=[SimpleNamespace(ip="127.0.1.1", is_IPv4=True)]),
                SimpleNamespace(ips=[SimpleNamespace(ip="10.42.0.1", is_IPv4=True),
                                     SimpleNamespace(ip=("fe80::1", 0, 2), is_IPv4=False)])]
    monkeypatch.setattr(ifaddr, "get_adapters", lambda: adapters)
    assert _svc._network_addresses() == ["10.42.0.1"]

    import zeroconf

    announced = []
    monkeypatch.setattr(zeroconf, "Zeroconf", lambda: SimpleNamespace(
        register_service=announced.append, unregister_service=lambda _: None, close=lambda: None))
    _svc._register_mdns()
    _svc._unregister_mdns()
    assert announced[0].parsed_addresses() == ["10.42.0.1"]
