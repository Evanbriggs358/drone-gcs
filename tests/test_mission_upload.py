"""The upload endpoint against a stand-in flight controller."""

from __future__ import annotations

import importlib
from contextlib import contextmanager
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
        self.store_speed_as = store_speed_as
        self.mission, self.count, self.inbox = {}, 0, []
        self.params = {"WP_SPD": 10.0, "WP_ACC": 2.5, "RTL_ALT_M": 15.0, "RTL_SPEED_MS": 0.0,
                       "FS_THR_ENABLE": 1, "FS_GCS_ENABLE": 0, "FS_EKF_ACTION": 1,
                       "BATT_FS_LOW_ACT": 0, "BATT_FS_CRT_ACT": 0, "BATT_LOW_VOLT": 10.5,
                       "BATT_CRT_VOLT": 0}

    def mission_count_send(self, _sys, _comp, count, _type):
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
        name = name.decode()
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
        @contextmanager
        def link():
            yield fc

        worker = SimpleNamespace(exclusive_link=link, vehicle=SimpleNamespace(cells=6),
                                 survey_plan=None)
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
