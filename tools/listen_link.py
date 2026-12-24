"""Listen to the flight controller from the Pi, without sending anything.

For the first link test in LINK_TEST_PLAN.md. Runs on the Pi only:

    python tools/listen_link.py --seconds 60
    python tools/listen_link.py --seconds 10 --expect silence

The port is opened for reading only, so the operating system refuses any write. It
also turns off echo: a Linux serial port otherwise sends received bytes straight back.
The Pi's own count of bytes sent is read before and after, as proof.
"""

from __future__ import annotations

import argparse
import os
import select
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

import _path  # noqa: F401
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from gcs.link.counter import LinkCounter

TIOCGICOUNT = 0x545D  # Linux: what the serial hardware has counted
ARMED = mavlink.MAV_MODE_FLAG_SAFETY_ARMED
#: Heartbeats come once a second. This allows for a few seconds of starting and stopping.
MOST_MISSING_HEARTBEATS = 5


def open_for_reading(device: str, baud: int) -> int:
    import fcntl
    import termios

    fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        speed = getattr(termios, f"B{baud}")
        settings = termios.tcgetattr(fd)
        settings[0] = settings[1] = settings[3] = 0  # raw: no echo, nothing altered
        settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        settings[4] = settings[5] = speed
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        now = termios.tcgetattr(fd)
        if now[3] & termios.ECHO or now[4] != speed or now[5] != speed:
            raise OSError("the serial port did not accept its settings")
        fcntl.ioctl(fd, termios.TIOCEXCL)  # no other program can open it meanwhile
        termios.tcflush(fd, termios.TCIFLUSH)
    except BaseException:
        os.close(fd)
        raise
    return fd


def port_counts(fd: int) -> dict | None:
    """What the serial hardware has counted, or None if this port cannot say."""
    import fcntl

    try:
        raw = fcntl.ioctl(fd, TIOCGICOUNT, bytes(80))
    except OSError:
        return None
    names = ("received", "sent", "framing", "overrun", "parity", "break")
    return dict(zip(names, struct.unpack("20i", raw)[4:10]))


class Listener:
    """Works on bytes only, so it can be tested without a serial port."""

    def __init__(self) -> None:
        self.counter = LinkCounter()
        self.bytes = 0
        self.armed = False
        self.kinds: set[tuple[int, int]] = set()
        self._parser = mavlink.MAVLink(None)  # no output: an attempt to send would fail
        self._parser.robust_parsing = True

    def feed(self, data: bytes) -> None:
        self.bytes += len(data)
        msg = self._parser.parse_char(data)
        while msg is not None:
            before = self.counter.received["HEARTBEAT"]
            self.counter.note(msg)
            if self.counter.received["HEARTBEAT"] > before:
                self.armed |= bool(msg.base_mode & ARMED)
                self.kinds.add((msg.autopilot, msg.type))
            msg = self._parser.parse_char(b"")

    def problems(self, seconds: float, counts: dict | None, silence: bool = False) -> list[str]:
        """Why this is not a pass. Empty if it is one."""
        found = []
        beats = self.counter.received["HEARTBEAT"]
        if self.armed:
            found.append("the flight controller says it is ARMED")
        if silence:
            if self.counter.connections:
                found.append("messages arrived when the flight controller should be off")
        else:
            if beats < seconds - MOST_MISSING_HEARTBEATS:
                found.append(f"only {beats} heartbeats in {seconds:.0f} s")
            if beats and self.kinds != {
                (mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, mavlink.MAV_TYPE_QUADROTOR)
            }:
                found.append(f"it is not an ArduCopter quadcopter: {sorted(self.kinds)}")
            if self.counter.damaged:
                found.append(f"{self.counter.damaged} damaged")
            if self.counter.missing:
                found.append(f"{self.counter.missing} missing")
        if counts is None:
            found.append("this port cannot prove that nothing was sent")
        elif counts["sent"]:
            found.append(f"{counts['sent']} bytes were SENT")
        return found


def listen(fd: int, listener: Listener, seconds: float, save=None) -> float:
    """Returns how long it listened: less than asked if the aircraft is armed."""
    start = time.monotonic()
    shown = 0
    while (elapsed := time.monotonic() - start) < seconds and not listener.armed:
        if select.select([fd], [], [], 0.2)[0]:
            data = os.read(fd, 4096)
            if save is not None:
                save.write(data)
            listener.feed(data)
        if elapsed // 10 > shown:
            shown = elapsed // 10
            print(f"  {elapsed:.0f} s: {listener.counter.received['HEARTBEAT']} heartbeats",
                  flush=True)
    return elapsed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="/dev/serial0")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--expect", choices=("heartbeats", "silence"), default="heartbeats")
    parser.add_argument("--save", type=Path, default=Path.home() / "link-tests")
    args = parser.parse_args()
    if sys.platform != "linux":
        parser.error("this runs on the Raspberry Pi")

    args.save.mkdir(parents=True, exist_ok=True)
    recording = args.save / f"{datetime.now():%Y-%m-%d_%H%M%S}.bin"
    listener = Listener()
    fd = open_for_reading(args.port, args.baud)
    try:
        before = port_counts(fd)
        print(f"Listening to {args.port} at {args.baud} for {args.seconds:.0f} s. Sending nothing.")
        with recording.open("xb") as save:
            elapsed = listen(fd, listener, args.seconds, save)
        after = port_counts(fd)
    finally:
        os.close(fd)

    counts = {k: after[k] - before[k] for k in after} if before and after else None
    print(f"\nBytes received   {listener.bytes}")
    print(f"Messages         {dict(listener.counter.received) or 'none'}")
    print(f"Damaged          {listener.counter.damaged}")
    print(f"Missing          {listener.counter.missing}")
    print(f"Armed            {'YES' if listener.armed else 'no'}")
    print(f"Serial hardware  {counts or 'no counts from this port'}")
    print(f"Recording        {recording}")
    if listener.armed:
        print("\nSTOP: it says it is ARMED. Unplug the flight controller's USB now.")
        return 2
    problems = listener.problems(elapsed, counts, silence=args.expect == "silence")
    print("\nNOT A PASS: " + "; ".join(problems) if problems else "\nPASS")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
