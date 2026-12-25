"""The service must ask for telemetry itself: ArduCopter sends none by default."""

from __future__ import annotations

import importlib
import os
import socket
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest
from pymavlink import mavutil

from gcs.link.streams import (
    QUIET_AFTER_S,
    RETRY_EVERY_S,
    TELEMETRY_RATES_HZ,
    TelemetryRequester,
)

mavlink = mavutil.mavlink
_svc = importlib.import_module("gcs.companion.service")
ALL = set(TELEMETRY_RATES_HZ)


class Msg(SimpleNamespace):
    def get_type(self):
        return self.kind

    def get_srcSystem(self):
        return getattr(self, "system", 1)

    def get_srcComponent(self):
        return getattr(self, "component", 1)


def heartbeat(**kw):
    return Msg(kind="HEARTBEAT", type=2, base_mode=0, custom_mode=5, **kw)


class FakeLink:
    """Records requests, and optionally replays queued messages."""

    def __init__(self, messages=()):
        self.target_system = 1
        self.target_component = 0
        self.sent: list[tuple] = []
        self.messages = list(messages)
        self.closed = False
        self.mav = SimpleNamespace(
            command_long_send=lambda *a: self.sent.append(a),
            param_request_read_send=lambda *_: None,
        )

    def requested(self) -> set[str]:
        return {mavlink.mavlink_map[a[4]].msgname for a in self.sent
                if a[2] == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL}

    def close(self):
        self.closed = True

    def wait_heartbeat(self, timeout=None):
        return heartbeat()

    def recv_match(self, **_):
        if self.messages:
            item = self.messages.pop(0)
            if isinstance(item, Exception):
                raise item
            return item
        time.sleep(0.005)
        return None


@pytest.fixture()
def clock():
    return SimpleNamespace(now=100.0)


@pytest.fixture()
def requester(clock):
    return TelemetryRequester(clock=lambda: clock.now)


def test_requests_everything_after_first_heartbeat(requester):
    link = FakeLink()
    requester.note(heartbeat())
    requester.update(link)

    assert link.requested() == ALL
    for args in link.sent:
        system, component, command, _, message_id, interval_us = args[:6]
        assert (system, component) == (1, mavlink.MAV_COMP_ID_AUTOPILOT1)
        assert command == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL
        name = mavlink.mavlink_map[message_id].msgname
        assert interval_us == pytest.approx(1e6 / TELEMETRY_RATES_HZ[name])


def test_covers_what_preflight_needs():
    assert {"GPS_RAW_INT", "SYS_STATUS", "GLOBAL_POSITION_INT"} <= ALL
    assert all(1 / hz < QUIET_AFTER_S / 2 for hz in TELEMETRY_RATES_HZ.values())


def test_silent_until_the_autopilot_is_heard(requester):
    link = FakeLink()
    requester.update(link)
    requester.note(heartbeat(component=154))  # a gimbal, not the autopilot
    requester.update(link)
    assert link.sent == []


def test_does_not_transmit_after_heartbeats_stop(requester, clock):
    link = FakeLink()
    requester.note(heartbeat())
    clock.now += 60
    requester.update(link)
    assert link.sent == []


def test_does_not_flood_while_waiting(requester, clock):
    link = FakeLink()
    requester.note(heartbeat())
    requester.update(link)
    clock.now += RETRY_EVERY_S / 2
    requester.note(heartbeat())
    assert requester.update(link) == []


def test_asks_again_only_for_what_is_missing(requester, clock):
    link = FakeLink()
    requester.note(heartbeat())
    requester.update(link)

    clock.now += RETRY_EVERY_S
    requester.note(heartbeat())
    for name in ALL - {"SYS_STATUS"}:
        requester.note(Msg(kind=name))
    assert requester.update(link) == ["SYS_STATUS"]


def test_healthy_telemetry_is_left_alone(requester, clock):
    link = FakeLink()
    for _ in range(30):
        requester.note(heartbeat())
        for name in ALL:
            requester.note(Msg(kind=name))
        requester.update(link)
        clock.now += 1
    assert link.sent == []


def test_autopilot_restart_on_the_same_wire(requester, clock):
    """Heartbeats resume after a restart, but the requested rates are gone."""
    link = FakeLink()
    requester.note(heartbeat())
    for name in ALL:
        requester.note(Msg(kind=name))
    requester.update(link)
    assert link.sent == []

    clock.now += QUIET_AFTER_S + 1
    requester.note(heartbeat())
    requester.update(link)
    assert link.requested() == ALL


def test_refused_request_is_logged(requester, caplog):
    requester.note(Msg(
        kind="COMMAND_ACK", command=mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        result=mavlink.MAV_RESULT_DENIED,
    ))
    assert "refused" in caplog.text


def _run_worker(monkeypatch, links, until):
    """Drive the real worker loop over scripted links until a condition holds."""
    worker = _svc.CaptureWorker(camera=None)
    remaining = list(links)
    monkeypatch.setattr(worker, "_connect", lambda: remaining.pop(0))
    # Skip the pause between reconnects.
    real_wait = worker._stop.wait
    monkeypatch.setattr(worker._stop, "wait", lambda _=None: real_wait(0))
    worker.start()
    deadline = time.monotonic() + 5
    while not until() and time.monotonic() < deadline:
        time.sleep(0.01)
    worker.stop()
    assert not worker._thread.is_alive()
    return worker


def test_worker_requests_telemetry_on_connect(monkeypatch):
    link = FakeLink([heartbeat()])
    _run_worker(monkeypatch, [link], lambda: len(link.sent) >= len(ALL))
    assert link.requested() == ALL


def test_worker_requests_again_after_reconnect(monkeypatch):
    first = FakeLink([heartbeat(), Msg(kind="OTHER"), OSError("cable pulled")])
    second = FakeLink([heartbeat()])
    _run_worker(monkeypatch, [first, second], lambda: len(second.sent) >= len(ALL))
    assert first.requested() == ALL
    assert first.closed
    assert second.requested() == ALL


def test_worker_reconnects_when_the_aircraft_goes_silent(monkeypatch):
    monkeypatch.setattr(_svc, "SILENT_LINK_S", 0.1)
    first, second = FakeLink([heartbeat()]), FakeLink([heartbeat()])
    third = FakeLink()
    _run_worker(monkeypatch, [first, second] + [third] * 100, lambda: second.sent)
    assert first.closed
    assert second.requested() == ALL


def test_long_upload_does_not_look_like_silence(requester, clock):
    link = FakeLink()
    for name in ALL:
        requester.note(Msg(kind=name))
    clock.now += 60  # a mission upload had the link
    requester.resume()
    requester.note(heartbeat())
    assert requester.update(link) == []


def test_exclusive_use_restarts_the_quiet_timers(monkeypatch):
    worker = _svc.CaptureWorker(camera=None)
    worker._link = FakeLink()
    worker.link_status.connected = True
    clock = SimpleNamespace(now=100.0)
    worker.telemetry = TelemetryRequester(clock=lambda: clock.now)
    for name in ALL:
        worker.telemetry.note(Msg(kind=name))
    before = worker.vehicle.last_heartbeat_s = time.monotonic()
    with worker.exclusive_link():
        clock.now += 60
    assert worker._last_heard >= before
    assert worker.telemetry.missing() == []


def test_closed_tcp_link_is_noticed_and_reopened(monkeypatch):
    """A MAVLink router restarting closes the socket cleanly, with no error."""
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    beat = mav.heartbeat_encode(2, 3, 0, 5, 3).pack(mav)
    server = socket.create_server(("127.0.0.1", 0))
    server.settimeout(5)
    monkeypatch.setattr(_svc, "FC_ENDPOINT", f"tcp:127.0.0.1:{server.getsockname()[1]}")

    worker = _svc.CaptureWorker(camera=None)
    real_wait = worker._stop.wait
    monkeypatch.setattr(worker._stop, "wait", lambda _=None: real_wait(0))
    try:
        worker.start()
        first, _ = server.accept()
        first.sendall(beat + beat)
        first.settimeout(5)
        assert first.recv(4096)[0] == 0xFD  # requests arrived, as MAVLink 2
        first.shutdown(socket.SHUT_WR)

        second, _ = server.accept()
        second.sendall(beat + beat)
        second.settimeout(5)
        assert second.recv(4096)[0] == 0xFD
        first.close()
        second.close()
    finally:
        server.close()
        worker.stop()


def test_mavlink2_even_when_serial_opens_mid_message():
    """The first byte read may be anything, including a MAVLink 1 start byte."""
    code = (
        "import gcs.companion.service\n"
        "from pymavlink import mavutil\n"
        "link = mavutil.mavfile(None, 'test')\n"
        "link.auto_mavlink_version(b'\\xfe\\x00\\x01')\n"
        "print(link.WIRE_PROTOCOL_VERSION)\n"
    )
    env = {k: v for k, v in os.environ.items() if k != "MAVLINK20"}
    env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
    out = subprocess.run(
        [sys.executable, "-c", code], env=env, capture_output=True, text=True, timeout=30
    )
    assert out.stdout.split()[-1] == "2.0", out.stderr


def test_serial_support_is_installed():
    """pymavlink needs pyserial for the real link but does not declare it."""
    assert importlib.import_module("serial").Serial
