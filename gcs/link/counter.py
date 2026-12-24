"""Count what arrives from the flight controller, and what was damaged or lost.

Used by the listening script and by the Pi's service, so both mean the same thing.
"""

from __future__ import annotations

from collections import Counter

AUTOPILOT = 1  # MAV_COMP_ID_AUTOPILOT1
NOT_AN_AUTOPILOT = 8  # MAV_AUTOPILOT_INVALID, which ground stations and gimbals report


class LinkCounter:
    def __init__(self) -> None:
        self.received: Counter[str] = Counter()
        #: Messages that arrived with errors in them.
        self.damaged = 0
        #: Gaps in the flight controller's own numbering. A damaged message is
        #: usually in here too, because its number was never read.
        self.missing = 0
        self.connections = 0
        self._system: int | None = None
        self.new_connection()

    def new_connection(self) -> None:
        """Opening a port part-way through a message is not damage."""
        self._last_seq: int | None = None
        self._started = False
        self._in_noise = False

    def note(self, msg) -> None:
        kind = msg.get_type()
        if kind == "BAD_DATA":
            # Stray bytes arrive one by one, so a run of them counts once.
            noise = "CRC" not in msg.reason
            if self._started and not (noise and self._in_noise):
                self.damaged += 1
            self._in_noise = noise
            return
        if not self._started:
            self._started = True
            self.connections += 1
        self._in_noise = False

        if msg.get_srcComponent() != AUTOPILOT:
            return
        if self._system is None:
            if kind != "HEARTBEAT" or msg.autopilot == NOT_AN_AUTOPILOT:
                return
            self._system = msg.get_srcSystem()
        # Mission Planner's messages can be passed on to this port. They keep their
        # own numbers, with gaps, so counting them would invent lost messages.
        if msg.get_srcSystem() != self._system:
            return
        self.received[kind] += 1
        seq = msg.get_seq()
        if self._last_seq is not None:
            self.missing += (seq - self._last_seq - 1) % 256
        self._last_seq = seq

    def as_dict(self) -> dict:
        return {
            "received": dict(self.received),
            "damaged": self.damaged,
            "missing": self.missing,
            "connections": self.connections,
        }
