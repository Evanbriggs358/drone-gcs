"""The listening script, on made-up data. Nothing here opens a real serial port."""

from __future__ import annotations

import importlib.util
import os
import sys
import threading
import time
from pathlib import Path

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

TOOLS = Path(__file__).resolve().parent.parent / "tools"
sys.path.insert(0, str(TOOLS))
spec = importlib.util.spec_from_file_location("listen_link", TOOLS / "listen_link.py")
listen_link = importlib.util.module_from_spec(spec)
spec.loader.exec_module(listen_link)

NOTHING_SENT = {"sent": 0}


class Sender:
    """A made-up flight controller, or anything else that talks MAVLink."""

    def __init__(self, system=1, component=1):
        self.mav = mavlink.MAVLink(None, srcSystem=system, srcComponent=component)

    def pack(self, msg) -> bytes:
        data = bytes(msg.pack(self.mav))
        self.mav.seq = (self.mav.seq + 1) % 256
        return data

    def beat(self, armed=False, kind=mavlink.MAV_TYPE_QUADROTOR,
             autopilot=mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA) -> bytes:
        mode = 81 | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
        return self.pack(self.mav.heartbeat_encode(kind, autopilot, mode, 0, 3))


def heard(*parts: bytes, chunk: int | None = None):
    listener, data = listen_link.Listener(), b"".join(parts)
    for i in range(0, len(data), chunk or len(data) or 1):
        listener.feed(data[i:i + (chunk or len(data))])
    return listener


@pytest.mark.parametrize("chunk", [None, 1, 7])
def test_a_minute_of_heartbeats_passes(chunk):
    fc = Sender()
    listener = heard(*[fc.beat() for _ in range(300)], chunk=chunk)
    assert listener.counter.received["HEARTBEAT"] == 300  # numbers wrap at 256
    assert listener.problems(300, NOTHING_SENT) == []


def test_opening_the_port_in_the_middle_of_a_message_is_not_damage():
    fc = Sender()
    listener = heard(fc.beat()[5:], *[fc.beat() for _ in range(60)])
    assert listener.problems(60, NOTHING_SENT) == []


def test_damaged_and_missing_messages_are_counted():
    fc = Sender()
    beats = [bytearray(fc.beat()) for _ in range(60)]
    beats[20][12] ^= 0xFF
    del beats[40:43]
    listener = heard(*beats)
    assert listener.counter.damaged == 1
    assert listener.counter.missing == 4  # the damaged one, and the three never sent
    assert {"1 damaged", "4 missing"} <= set(listener.problems(60, NOTHING_SENT))


def test_noise_between_messages_counts_once():
    fc = Sender()
    listener = heard(fc.beat(), b"\x00\x11\x22\x33", fc.beat())
    assert (listener.counter.damaged, listener.counter.missing) == (1, 0)


def test_messages_passed_on_from_mission_planner_do_not_look_like_losses():
    fc, planner, gimbal = Sender(), Sender(system=255, component=190), Sender(component=154)
    parts = []
    for _ in range(60):
        planner.mav.seq = (planner.mav.seq + 9) % 256
        parts += [planner.beat(armed=True, kind=mavlink.MAV_TYPE_GCS,
                               autopilot=mavlink.MAV_AUTOPILOT_INVALID),
                  gimbal.beat(autopilot=mavlink.MAV_AUTOPILOT_INVALID), fc.beat()]
    listener = heard(*parts)
    assert listener.counter.received["HEARTBEAT"] == 60
    assert listener.problems(60, NOTHING_SENT) == []


def test_armed_is_never_a_pass():
    fc = Sender()
    listener = heard(*[fc.beat() for _ in range(59)], fc.beat(armed=True))
    assert listener.armed and "ARMED" in listener.problems(60, NOTHING_SENT)[0]


@pytest.mark.parametrize("beats, passes", [(55, True), (54, False), (0, False)])
def test_enough_heartbeats_are_needed(beats, passes):
    fc = Sender()
    assert (heard(*[fc.beat() for _ in range(beats)]).problems(60, NOTHING_SENT) == []) is passes


def test_a_different_vehicle_is_not_a_pass():
    fc = Sender()
    listener = heard(*[fc.beat(kind=mavlink.MAV_TYPE_FIXED_WING) for _ in range(60)])
    assert "not an ArduCopter quadcopter" in listener.problems(60, NOTHING_SENT)[0]


@pytest.mark.parametrize("counts", [None, {"sent": 1}])
def test_it_must_be_proven_that_nothing_was_sent(counts):
    fc = Sender()
    assert heard(*[fc.beat() for _ in range(60)]).problems(60, counts)


def test_silence():
    assert heard().problems(10, NOTHING_SENT, silence=True) == []
    # An unpowered board can leave the wire low, which reads as a few stray bytes.
    assert heard(b"\x00\x00").problems(10, NOTHING_SENT, silence=True) == []
    assert heard(Sender().beat()).problems(10, NOTHING_SENT, silence=True)


@pytest.mark.skipif(sys.platform != "linux", reason="needs a Linux serial port")
class TestStandInPort:
    """A pretend serial port made by the operating system."""

    @pytest.fixture
    def port(self):
        far, near = os.openpty()
        yield far, os.ttyname(near)
        os.close(far)
        os.close(near)

    def test_nothing_can_be_sent_and_nothing_is_echoed(self, port):
        import select

        far, name = port
        fd = listen_link.open_for_reading(name, 921600)
        try:
            with pytest.raises(OSError):
                os.write(fd, b"x")
            fc, listener = Sender(), listen_link.Listener()

            def talk():
                for _ in range(20):
                    os.write(far, fc.beat())
                    time.sleep(0.02)

            thread = threading.Thread(target=talk)
            thread.start()
            listen_link.listen(fd, listener, 1.0)
            thread.join()
            assert listener.counter.received["HEARTBEAT"] == 20
            assert listener.counter.damaged == listener.counter.missing == 0
            assert select.select([far], [], [], 0.2)[0] == []  # nothing came back
        finally:
            os.close(fd)

    def test_it_stops_at_once_when_armed(self, port):
        far, name = port
        fd = listen_link.open_for_reading(name, 921600)
        try:
            os.write(far, Sender().beat(armed=True))
            listener = listen_link.Listener()
            assert listen_link.listen(fd, listener, 30) < 2 and listener.armed
        finally:
            os.close(fd)
