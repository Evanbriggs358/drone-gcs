"""A link test must not be able to change the flight controller. No hardware is used."""

from __future__ import annotations

import importlib
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from gcs.companion.camera import FakeCamera
from gcs.link.watch_only import describe

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import check_settings  # noqa: E402
import watch_link  # noqa: E402

_svc = importlib.import_module("gcs.companion.service")


def until(condition, seconds=10):
    end = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.01)


class MadeUpAutopilot:
    """Sends heartbeats on a network port, and keeps everything it is sent."""

    def __init__(self):
        self.server = socket.create_server(("127.0.0.1", 0))
        self.endpoint = f"tcp:127.0.0.1:{self.server.getsockname()[1]}"
        self.heard, self.stop = [], False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        conn, _ = self.server.accept()
        conn.settimeout(0.02)
        out = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        parser = mavlink.MAVLink(None)
        while not self.stop:
            for _ in range(2):
                conn.sendall(out.heartbeat_encode(2, 3, 81, 0, 3).pack(out))
                out.seq = (out.seq + 1) % 256
            try:
                data = conn.recv(4096)
            except TimeoutError:
                continue
            msg = parser.parse_char(data)
            while msg:
                self.heard.append(msg)
                msg = parser.parse_char(b"")
        conn.close()


@pytest.fixture
def watching(monkeypatch, tmp_path):
    autopilot = MadeUpAutopilot()
    monkeypatch.setattr(_svc, "WATCH_ONLY", True)
    monkeypatch.setattr(_svc, "FC_ENDPOINT", autopilot.endpoint)
    monkeypatch.setattr(_svc, "PHOTO_ROOT", tmp_path)
    worker = _svc.CaptureWorker(FakeCamera())
    monkeypatch.setattr(_svc, "worker", worker)
    worker.start()
    until(lambda: worker.link_status.connected and len(autopilot.heard) >= 8)
    yield worker, autopilot
    worker.stop()
    autopilot.stop = True


def only_asks(msg) -> bool:
    return msg.get_type() == "PARAM_REQUEST_READ" or (
        msg.get_type() == "COMMAND_LONG"
        and (msg.command == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL
             or (msg.command, msg.param1) == (mavlink.MAV_CMD_REQUEST_MESSAGE, 148)))


def test_nothing_but_questions_reaches_the_flight_controller(watching):
    worker, autopilot = watching
    link = worker._link
    link.mav.param_set_send(1, 1, b"FENCE_ENABLE", 1, 9)
    link.mav.command_long_send(1, 1, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    link.mav.command_long_send(1, 1, mavlink.MAV_CMD_DO_SET_MODE, 0, 1, 6, 0, 0, 0, 0, 0)
    link.mav.set_mode_send(1, 1, 6)
    link.mav.mission_count_send(1, 1, 5)
    link.mav.mission_clear_all_send(1, 1)
    link.mav.request_data_stream_send(1, 1, 0, 4, 1)
    link.arducopter_arm()
    link.write(b"anything else")
    before = len(autopilot.heard)
    link.mav.param_request_read_send(1, 1, b"FENCE_ENABLE", -1)  # and questions still work
    until(lambda: len(autopilot.heard) > before)
    assert all(only_asks(msg) for msg in autopilot.heard)
    counts = worker.watch_only.as_dict()
    assert sum(counts["blocked"].values()) == 9
    assert set(counts["sent"]) == {
        "read a setting", "ask for readings", "ask which board it is"}


def test_every_button_is_refused(watching):
    client = TestClient(_svc.app)
    routes = [(route.path, method) for route in _svc.app.routes
              for method in getattr(route, "methods", None) or ()
              if method not in ("GET", "HEAD")]
    assert {"/mode", "/mission/upload", "/arm"} <= {path for path, _ in routes}
    for path, method in routes:
        reply = client.request(method, path, json={})
        assert reply.status_code == 409 and "link test" in reply.json()["detail"]
    assert client.get("/health").json()["watch_only"] is True
    assert client.get("/status").json()["link_quality"]["received"]["HEARTBEAT"] > 0


def test_the_lock_is_off_unless_asked_for():
    assert _svc.WATCH_ONLY is False and _svc.worker.watch_only is None


@pytest.mark.parametrize("version", [1, 2])
def test_messages_are_recognised_in_both_mavlink_versions(version):
    out = mavlink.MAVLink(None)

    def pack(msg):
        return msg.pack(out, force_mavlink1=version == 1)

    rate = out.command_long_encode(1, 1, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 30, 1e5, 0, 0, 0, 0, 0)
    arm = out.command_long_encode(1, 1, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    for message, allowed in ((148, True), (242, False)):
        once = out.command_long_encode(1, 1, 512, 0, message, 0, 0, 0, 0, 0, 0)
        assert describe(pack(once))[1] is allowed
    assert describe(pack(rate)) == ("ask for readings", True)
    assert describe(pack(arm)) == ("command 400", False)
    assert describe(pack(out.param_request_read_encode(1, 1, b"X", -1))) == ("read a setting", True)
    assert describe(pack(out.param_set_encode(1, 1, b"X", 1, 9))) == ("PARAM_SET", False)
    read = pack(out.param_request_read_encode(1, 1, b"X", -1))
    assert not describe(read + pack(arm))[1] and not describe(read[:-1])[1]
    assert describe(b"") == ("unknown bytes", False)


# -- the watcher -----------------------------------------------------------

def status(seconds=0, damaged=0, missing=0, connections=1, rate=1.0, blocked=None):
    received = {k: int(hz * seconds * rate) for k, hz in watch_link.TELEMETRY_RATES_HZ.items()}
    return {
        "link_quality": {"received": received, "damaged": damaged, "missing": missing,
                         "connections": connections},
        "watch_only": {"sent": {}, "blocked": blocked or {}},
        "link": {"connected": True}, "vehicle": {"armed": False},
    }


@pytest.mark.parametrize("end, problem", [
    ({}, None),
    ({"damaged": 40, "missing": 40}, None),            # 40 in 6900
    ({"damaged": 100, "missing": 100}, "damaged or missing"),
    ({"rate": 0.8}, "times a second"),
    ({"connections": 2}, "dropped"),
    ({"blocked": {"PARAM_SET": 1}}, "blocked"),
])
def test_the_watcher_judges_five_minutes(end, problem):
    _, problems = watch_link.judge(status(), status(300, **end), 300)
    assert (problem is None) == (problems == [])
    assert problem is None or any(problem in p for p in problems)


# -- the settings file -----------------------------------------------------

def good_settings() -> dict:
    s = {f"FILLER_{i}": i for i in range(400)}
    s |= check_settings.FIXED | {k: v for k, (v, _) in check_settings.PORTS.items()}
    s |= {"INS_ACC_ID": 3081250, "INS_ACCOFFS_X": 0.02, "INS_ACCSCAL_X": 0.998,
          "INS_ACCSCAL_Y": 1.001, "INS_ACCSCAL_Z": 1.003, "COMPASS_ENABLE": 1,
          "COMPASS_DEV_ID": 97539, "COMPASS_USE": 1, "COMPASS_OFS_X": 40.5,
          "MAV2_POSITION": 0, "STAT_RUNTIME": 10}
    for i in range(1, 5):
        s |= {f"RC{i}_MIN": 988, f"RC{i}_TRIM": 1500, f"RC{i}_MAX": 2012}
    return s


def save(path, settings):
    path.write_text("#saved by Mission Planner\n" +
                    "".join(f"{k},{v}\n" for k, v in settings.items()))
    return path


def test_a_calibrated_drone_looks_calibrated(tmp_path):
    s = check_settings.read_settings(save(tmp_path / "a.param", good_settings()))
    for check in (check_settings.accelerometer, check_settings.compass, check_settings.radio):
        assert check(s)[0], check(s)
    assert "WRONG" not in {mark for mark, _ in check_settings.compare_with_handoff(s)}


@pytest.mark.parametrize("check, change", [
    ("accelerometer", {"INS_ACCOFFS_X": 0}),
    ("accelerometer", {"INS_ACC_ID": 0}),
    ("accelerometer", {f"INS_ACCSCAL_{a}": 1 for a in "XYZ"}),
    ("compass", {"COMPASS_OFS_X": 0}),
    ("compass", {"COMPASS_OFS_X": 2500}),
    ("compass", {"COMPASS_DEV_ID": 0}),
    ("compass", {"COMPASS_ENABLE": 0}),
    ("radio", {"RC2_MIN": 1350}),
    ("radio", {"RC4_TRIM": 2050}),
    ("radio", {f"RC{i}_{k}": v for i in range(1, 5)
               for k, v in (("MIN", 1100), ("TRIM", 1500), ("MAX", 1900))}),
])
def test_what_is_not_calibrated_is_reported(check, change):
    assert not getattr(check_settings, check)(good_settings() | change)[0]


def test_a_wrong_setting_is_named():
    found = check_settings.compare_with_handoff(good_settings() | {"SERVO2_FUNCTION": 34})
    assert [text for mark, text in found if mark == "WRONG"] == [
        "SERVO2_FUNCTION is 34, and the handoff says 33"]


def test_a_change_of_one_in_a_large_number_is_a_change():
    before, after = {"INS_ACC_ID": 3081250.0}, {"INS_ACC_ID": 3081251.0}
    assert check_settings.differences(before, after)["settings"]


def test_differences_are_sorted_by_importance():
    after = good_settings() | {"MAV2_POSITION": 5, "STAT_RUNTIME": 99, "FENCE_ENABLE": 1,
                               "INS_ACCSCAL_X": 0.9980000001}
    found = check_settings.differences(good_settings(), after)
    assert found == {"settings": ["FENCE_ENABLE: not in the file -> 1"],
                     "rates": ["MAV2_POSITION: 0 -> 5"], "by itself": ["STAT_RUNTIME: 10 -> 99"]}


def test_the_checker_never_changes_the_file(tmp_path, monkeypatch, capsys):
    path = save(tmp_path / "a.param", good_settings())
    before = path.read_bytes(), path.stat().st_mtime_ns
    monkeypatch.setattr(sys, "argv", ["x", str(path), "--compare", str(path)])
    assert check_settings.main() == 0
    monkeypatch.setattr(sys, "argv", ["x", str(path)])
    assert check_settings.main() == 0 and "looks calibrated" in capsys.readouterr().out
    assert (path.read_bytes(), path.stat().st_mtime_ns) == before


def test_part_of_a_file_is_refused(tmp_path):
    with pytest.raises(ValueError, match="not complete"):
        check_settings.read_settings(save(tmp_path / "a.param", {"A": 1}))


# -- the crash log ---------------------------------------------------------

def test_a_crash_inside_python_is_written_down(tmp_path):
    path = tmp_path / "logs" / "crash.txt"
    # deploy/test-pi.sh keeps the memory of a crashed process. Not of this one.
    no_memory_file = ("import resource; resource.setrlimit(resource.RLIMIT_CORE, (0, 0)); "
                      if sys.platform == "linux" else "")
    code = (no_memory_file +
            "from pathlib import Path; from gcs.companion import crash_log; import os; "
            f"crash_log.start(Path({str(path)!r})); os.abort()")
    assert subprocess.run([sys.executable, "-c", code], capture_output=True).returncode != 0
    text = path.read_text()
    assert text.startswith("--- started") and "Aborted" in text and "<module>" in text


def test_a_broken_card_does_not_stop_the_service(tmp_path):
    (tmp_path / "file").write_text("")
    code = ("from pathlib import Path; from gcs.companion import crash_log; "
            f"assert crash_log.start(Path({str(tmp_path / 'file' / 'x' / 'c.txt')!r})) is None")
    subprocess.run([sys.executable, "-c", code], check=True, timeout=30)
