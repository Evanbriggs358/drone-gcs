"""The upload endpoint against a stand-in flight controller."""

from __future__ import annotations

import importlib
import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient
from pymavlink import mavutil

_svc = importlib.import_module("gcs.companion.service")
CHANGE_SPEED = mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED

BODY = {
    "waypoints": [[47.6, -122.3], [47.601, -122.3], [47.601, -122.301], [47.6, -122.301]],
    "altitude_m": 40, "trigger_distance_m": 12, "ground_speed_ms": 6.5, "fence": False,
}


class Msg(SimpleNamespace):
    def get_type(self):
        return self.kind


class FlightController:
    """Stores a mission and parameters as ArduCopter 4.7 does."""

    target_system = target_component = 1

    def __init__(self, store_speed_as=None):
        self.mav = self
        self.vehicle = SimpleNamespace(
            armed=False, last_heartbeat_s=time.monotonic())
        self.store_speed_as = store_speed_as
        self.mission, self.count, self.inbox = {}, 0, []
        self.written, self.set_names = 0, []
        self.on_write = lambda count: None
        self.params = {"WP_SPD": 10.0, "WP_ACC": 2.5, "RTL_ALT_M": 15.0, "RTL_SPEED_MS": 0.0,
                       "FS_THR_ENABLE": 1, "FS_GCS_ENABLE": 0, "FS_EKF_ACTION": 1,
                       "BATT_FS_LOW_ACT": 0, "BATT_FS_CRT_ACT": 0, "BATT_LOW_VOLT": 10.5,
                       "BATT_CRT_VOLT": 0}

    def _wrote(self):
        self.written += 1
        self.on_write(self.written)

    def mission_count_send(self, _sys, _comp, count, _type):
        self._wrote()
        self.count = count
        self.inbox.append(Msg(kind="MISSION_REQUEST", seq=0))

    def mission_item_int_send(self, _s, _c, seq, frame, command, _cur, _auto,
                              p1, p2, p3, p4, x, y, z, _type):
        if command == CHANGE_SPEED and self.store_speed_as is not None:
            p2 = self.store_speed_as
        self.mission[seq] = Msg(kind="MISSION_ITEM_INT", seq=seq, frame=frame, command=command,
                                param1=p1, param2=p2, param3=p3, param4=p4, x=x, y=y, z=z)
        self.inbox.append(
            Msg(kind="MISSION_REQUEST", seq=seq + 1) if seq + 1 < self.count
            else Msg(kind="MISSION_ACK", type=0))

    def mission_request_list_send(self, *_):
        self.inbox.append(Msg(kind="MISSION_COUNT", count=len(self.mission)))

    def mission_request_int_send(self, _s, _c, seq, _type):
        self.inbox.append(self.mission[seq])

    def mission_ack_send(self, *_):
        pass

    def param_set_send(self, _s, _c, name, value, _type):
        self._wrote()
        name = name.decode()
        self.set_names.append(name)
        if name in self.params:  # names this firmware does not have get no answer
            self.params[name] = value
            self.inbox.append(Msg(kind="PARAM_VALUE", param_id=name, param_value=value))

    def param_request_read_send(self, _s, _c, name, _index):
        name = name.decode()
        if name in self.params:
            self.inbox.append(
                Msg(kind="PARAM_VALUE", param_id=name, param_value=self.params[name]))

    def recv_match(self, type=None, **_):
        wanted = [type] if isinstance(type, str) else type
        for n, msg in enumerate(self.inbox):
            if msg.kind in wanted:
                return self.inbox.pop(n)
        return None


@pytest.fixture()
def upload(tmp_path, monkeypatch):
    def send(fc, **changes):
        worker = _svc.CaptureWorker(camera=None)
        worker._link, worker.link_status.connected = fc, True
        worker.vehicle = fc.vehicle
        monkeypatch.setattr(_svc, "worker", worker)
        monkeypatch.setattr(_svc, "PHOTO_ROOT", tmp_path)
        # Names this firmware lacks would each wait 4 s for an answer.
        real = _svc._set_param
        monkeypatch.setattr(_svc, "_set_param", lambda l, n, v: real(l, n, v, timeout=0.01))
        return TestClient(_svc.app).post("/mission/upload", json={**BODY, **changes})

    return send


def test_planned_speed_is_stored_in_the_mission_and_as_the_default(upload):
    fc = FlightController()
    r = upload(fc)
    assert r.status_code == 200
    assert [m.param2 for m in fc.mission.values() if m.command == CHANGE_SPEED] == [6.5]
    # Pause then Resume drops the mission's speed and uses this instead.
    assert fc.params["WP_SPD"] == 6.5
    assert "WP_SPD" not in r.json()["failsafes"]["unconfirmed"]
    assert fc.params["WP_ACC"] == 2.5  # left alone


def test_a_speed_stored_wrongly_fails_the_upload(upload):
    r = upload(FlightController(store_speed_as=10.0))
    assert r.status_code == 502
    assert "speed sent 6.50 m/s, stored 10.00 m/s" in r.json()["detail"]


@pytest.mark.parametrize("volts", [25.2, 22.8, 21.0, None], ids=str)
def test_low_battery_limits_do_not_depend_on_how_full_it_is(upload, volts):
    fc = FlightController()
    fc.vehicle.battery_v = volts
    assert upload(fc).status_code == 200
    assert fc.params["BATT_LOW_VOLT"] == pytest.approx(21.6)
    assert fc.params["BATT_CRT_VOLT"] == pytest.approx(21.0)
    assert (fc.params["BATT_FS_LOW_ACT"], fc.params["BATT_FS_CRT_ACT"]) == (2, 1)


@pytest.mark.parametrize("before, after", [
    ((21.6, 21.0), (21.6, 21.0)),   # what the drone has now
    ((22.2, 21.6), (22.2, 21.6)),   # both higher
    ((22.2, 0.0), (22.2, 21.0)),    # each one is judged alone
    ((21.5, 21.3), (21.6, 21.3)),
    ((0.0, 0.0), (21.6, 21.0)),     # switched off
], ids=str)
def test_an_upload_never_lowers_a_battery_limit(upload, before, after):
    fc = FlightController()
    names = ("BATT_LOW_VOLT", "BATT_CRT_VOLT")
    fc.params.update(zip(names, before))
    unconfirmed = upload(fc).json()["failsafes"]["unconfirmed"]
    assert [fc.params[n] for n in names] == pytest.approx(after)
    assert not set(names) & set(unconfirmed)
    # One that is already high enough is not written at all.
    assert set(names) & set(fc.set_names) == {
        n for n, old, new in zip(names, before, after) if old != new}


def test_a_battery_limit_that_cannot_be_read_is_left_alone_and_reported(upload, monkeypatch):
    fc = FlightController()
    fc.params["BATT_LOW_VOLT"] = 22.2
    read = _svc._get_param
    monkeypatch.setattr(_svc, "_get_param", lambda link, name, *a, **k: (
        None if name == "BATT_LOW_VOLT" else read(link, name, *a, **k)))
    r = upload(fc)
    assert fc.params["BATT_LOW_VOLT"] == 22.2 and "BATT_LOW_VOLT" not in fc.set_names
    assert "BATT_LOW_VOLT" in r.json()["failsafes"]["unconfirmed"]


@pytest.mark.parametrize("simulator, status", [(False, 409), (True, 200)])
def test_a_simulator_battery_setting_is_refused_for_the_drone(
        upload, monkeypatch, simulator, status):
    monkeypatch.setattr(_svc, "BATTERY_CELLS", 3)
    monkeypatch.setattr(_svc, "SIMULATOR", simulator)
    fc = FlightController()
    r = upload(fc)
    assert r.status_code == status
    assert simulator or ("3-cell" in r.json()["detail"] and fc.written == 0)


def test_an_unconfirmed_default_speed_is_reported(upload):
    fc = FlightController()
    del fc.params["WP_SPD"]
    assert "WP_SPD" in upload(fc).json()["failsafes"]["unconfirmed"]


@pytest.mark.parametrize("speed", [0, -3, 31])
def test_impossible_speeds_are_refused(upload, speed):
    fc = FlightController()
    assert upload(fc, ground_speed_ms=speed).status_code == 422
    assert fc.mission == {}


def test_a_slow_survey_does_not_slow_the_return_home(upload):
    fc = FlightController()
    upload(fc, ground_speed_ms=2)
    assert (fc.params["WP_SPD"], fc.params["RTL_SPEED_MS"]) == (2, 10)


def test_a_return_speed_set_by_hand_is_kept(upload):
    fc = FlightController()
    fc.params["RTL_SPEED_MS"] = 6.0
    assert "RTL_SPEED_MS" not in upload(fc).json()["failsafes"]["unconfirmed"]
    assert fc.params["RTL_SPEED_MS"] == 6.0


def test_every_setting_written_exists_and_return_height_is_left_alone(upload):
    """Each unknown name waits 4 s, long enough to make the upload look failed."""
    fc = FlightController()
    assert upload(fc).json()["failsafes"]["unconfirmed"] == []
    assert fc.params["RTL_ALT_M"] == 15.0


def test_no_mission_is_left_on_the_aircraft_if_its_fence_fails(upload):
    fc = FlightController()
    tiny = [[47.6, -122.3], [47.6001, -122.3], [47.6001, -122.3001]]
    assert upload(fc, fence=True, boundary=tiny).status_code == 422
    assert fc.mission == {}


# -- never while armed ---------------------------------------------------------


@pytest.mark.parametrize("fence", [True, False])
def test_nothing_is_written_to_an_armed_aircraft(upload, fence):
    fc = FlightController()
    fc.vehicle.armed = True
    r = upload(fc, fence=fence)
    assert r.status_code == 409
    assert r.json()["detail"] == (
        "Nothing was uploaded: the drone is armed. Land, disarm, then upload again")
    assert fc.written == 0


@pytest.mark.parametrize("heard", [None, 0.0], ids=["never", "long ago"])
def test_nothing_is_written_if_it_might_be_armed(upload, heard):
    fc = FlightController()
    fc.vehicle.last_heartbeat_s = heard
    r = upload(fc)
    assert r.status_code == 409 and "whether it is armed" in r.json()["detail"]
    assert fc.written == 0


@pytest.mark.parametrize("last_write", [1, 2, 3, 6])
def test_arming_during_an_upload_stops_it(upload, last_write):
    """1 is the mission itself; the rest are settings, one at a time."""
    fc = FlightController()

    def arm(count):
        fc.vehicle.armed = count >= last_write

    fc.on_write = arm
    r = upload(fc)
    assert r.status_code == 409 and "Do not fly it" in r.json()["detail"]
    assert fc.written == last_write


def test_a_fence_is_not_followed_by_a_mission_if_armed_meanwhile(upload):
    fc = FlightController()
    square = [[47.599, -122.302], [47.602, -122.302], [47.602, -122.299], [47.599, -122.299]]
    fc.on_write = lambda count: setattr(fc.vehicle, "armed", True)
    assert upload(fc, fence=True, boundary=square).status_code != 200
    assert fc.written == 1  # the fence only


def test_every_write_goes_through_the_check(monkeypatch):
    """The one way to get the link for writing refuses, whoever asks."""
    worker = _svc.CaptureWorker(camera=None)
    fc = FlightController()
    worker._link, worker.link_status.connected, worker.vehicle = fc, True, fc.vehicle
    fc.vehicle.armed = True
    monkeypatch.setattr(_svc, "worker", worker)
    with pytest.raises(_svc.UploadRefused), worker.exclusive_link():
        pass
    with pytest.raises(_svc.UploadRefused):
        _svc._set_param(fc, "WP_SPD", 5)
    assert fc.written == 0


def test_a_fence_is_never_made_up(upload):
    """Without the drawn area there is nothing to fence, so nothing is written."""
    fc = FlightController()
    reply = upload(fc, fence=True)
    assert reply.status_code == 422 and "boundary" in reply.json()["detail"]
