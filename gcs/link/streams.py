"""Ask the flight controller for telemetry, and keep asking until it arrives.

ArduCopter sends nothing but heartbeats on a link until something requests more:
its default stream rates are all zero. Requests are also forgotten when the
flight controller restarts, and a request can be lost on a busy serial port. So
this does not trust that a request worked; it watches for each message and asks
again for whichever ones are missing.

Only the messages this software reads are requested, individually. Asking for
"all streams" would also bring raw sensors, RC channels and more, which is a
poor use of the flight controller's UART4, which has no DMA.
"""

from __future__ import annotations

import logging
import time
from collections.abc import Callable

from pymavlink import mavutil

mavlink = mavutil.mavlink
log = logging.getLogger(__name__)

#: Message name -> how often we want it, in Hz. Every rate must be comfortably
#: faster than ``QUIET_AFTER_S`` or a healthy message would look missing.
TELEMETRY_RATES_HZ: dict[str, float] = {
    "GLOBAL_POSITION_INT": 5.0,  # position, altitude, heading
    "ATTITUDE": 5.0,             # roll, pitch, yaw
    "VFR_HUD": 4.0,              # ground speed, climb
    "GPS_RAW_INT": 2.0,          # fix, satellites, HDOP
    "SYS_STATUS": 2.0,           # battery, sensor health
    "MISSION_CURRENT": 1.0,      # survey progress
    "EXTENDED_SYS_STATE": 2.0,   # on the ground or in the air
    "RC_CHANNELS": 2.0,          # where the throttle stick is
}

#: A message unseen for this long is treated as missing.
QUIET_AFTER_S = 5.0
#: Minimum gap between rounds of requests, so a deaf autopilot is not flooded.
RETRY_EVERY_S = 5.0
#: Only talk to an autopilot heard from this recently. Heartbeats come at 1 Hz.
HEARTBEAT_FRESH_S = 3.0

AUTOPILOT = mavlink.MAV_COMP_ID_AUTOPILOT1


class TelemetryRequester:
    """Tracks which telemetry is arriving and requests whatever is not.

    Not thread-safe: call it from the thread that reads the link, while holding
    the link.
    """

    def __init__(
        self,
        rates_hz: dict[str, float] | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._rates = dict(TELEMETRY_RATES_HZ if rates_hz is None else rates_hz)
        self._clock = clock
        self.reset()

    def reset(self) -> None:
        """Forget everything seen. Call for every new connection."""
        self._last_seen: dict[str, float] = {}
        self._last_heartbeat: float | None = None
        self._last_request: float | None = None

    def note(self, msg) -> None:
        """Record a message received from the vehicle."""
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            # A gimbal or other peripheral can share the aircraft's system ID.
            if msg.get_srcComponent() == AUTOPILOT:
                self._last_heartbeat = self._clock()
        elif kind in self._rates:
            self._last_seen[kind] = self._clock()
        elif (
            kind == "COMMAND_ACK"
            and msg.command == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL
            and msg.result != mavlink.MAV_RESULT_ACCEPTED
        ):
            log.warning("flight controller refused a telemetry request (result %s)", msg.result)

    def resume(self) -> None:
        """Restart the quiet timers after something else has used the link.

        Mission uploads read the link directly, so telemetry that arrived in the
        meantime was never noted here and would wrongly look missing.
        """
        now = self._clock()
        self._last_seen = {name: now for name in self._last_seen}

    def missing(self) -> list[str]:
        """Wanted messages that have not arrived recently."""
        now = self._clock()
        return [
            name for name in self._rates
            if name not in self._last_seen or now - self._last_seen[name] > QUIET_AFTER_S
        ]

    def update(self, link) -> list[str]:
        """Request missing telemetry if it is time to. Returns what was requested."""
        now = self._clock()
        if self._last_heartbeat is None or now - self._last_heartbeat > HEARTBEAT_FRESH_S:
            return []
        if self._last_request is not None and now - self._last_request < RETRY_EVERY_S:
            return []

        names = self.missing()
        if not names:
            return []

        if self._last_request is not None:
            log.warning("telemetry not arriving, asking again for: %s", ", ".join(names))
        self._last_request = now
        for name in names:
            link.mav.command_long_send(
                link.target_system,
                AUTOPILOT,
                mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                getattr(mavlink, f"MAVLINK_MSG_ID_{name}"),
                1_000_000 / self._rates[name],  # interval in microseconds
                0, 0, 0, 0, 0,
            )
        return names
