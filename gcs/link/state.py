"""Vehicle state, assembled from the MAVLink message stream.

ArduPilot reports vehicle state across a dozen message types at different rates.
This module folds them into one snapshot the rest of the app can read, so nothing
downstream has to know which message carried which field.

Pure data and pure functions — no sockets, no threads. Tests feed synthetic
messages, so the whole layer is verifiable without SITL or an aircraft.
"""

from __future__ import annotations

import os
import time
from dataclasses import dataclass, field
from enum import IntEnum

#: Cells in the drone's battery. Fixed, because voltage cannot tell a nearly empty 6-cell
#: battery (21.0 V) from a full 5-cell one. A simulator's battery is 12.6 V, so for one
#: with its usual settings start the service with DRONE_BATTERY_CELLS=3.
REAL_BATTERY_CELLS = 6
BATTERY_CELLS = int(os.environ.get("DRONE_BATTERY_CELLS", REAL_BATTERY_CELLS))
if not 1 <= BATTERY_CELLS <= 14:
    raise ValueError(f"DRONE_BATTERY_CELLS is {BATTERY_CELLS}, and it must be from 1 to 14")

#: Volts per cell at which the drone comes home, and at which it lands where it is.
LOW_CELL_V, CRITICAL_CELL_V = 3.6, 3.5

#: MAV_MODE_FLAG_SAFETY_ARMED
_ARMED_FLAG = 0b1000_0000

#: MAV_TYPE values that are not the aircraft: ground station (6), gimbal (26),
#: ADSB receiver (27), onboard controller (18), antenna tracker (5).
#: Their heartbeats must never be mistaken for the vehicle's.
_NON_VEHICLE_TYPES = frozenset({5, 6, 18, 26, 27})


#: MAV_LANDED_STATE. Anything else means airborne: flying, taking off or landing.
LANDED_UNKNOWN, LANDED_ON_GROUND = 0, 1

#: Reports older than this say nothing about now.
FRESH_S = 3.0
#: Height that counts as flying. Above the drift of a barometer on the ground.
AIRBORNE_ALT_M = 2.0


class GpsFix(IntEnum):
    NO_GPS = 0
    NO_FIX = 1
    FIX_2D = 2
    FIX_3D = 3
    DGPS = 4
    RTK_FLOAT = 5
    RTK_FIXED = 6

    @property
    def is_usable(self) -> bool:
        """3D fix or better. Below this, position hold and AUTO are unsafe."""
        return self >= GpsFix.FIX_3D


#: ArduCopter flight modes, keyed by HEARTBEAT.custom_mode.
COPTER_MODES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    7: "CIRCLE",
    9: "LAND",
    11: "DRIFT",
    13: "SPORT",
    14: "FLIP",
    15: "AUTOTUNE",
    16: "POSHOLD",
    17: "BRAKE",
    18: "THROW",
    19: "AVOID_ADSB",
    20: "GUIDED_NOGPS",
    21: "SMART_RTL",
    22: "FLOWHOLD",
    23: "FOLLOW",
    24: "ZIGZAG",
    25: "SYSTEMID",
    26: "AUTOROTATE",
    27: "AUTO_RTL",
}


@dataclass
class VehicleState:
    """Latest known state of the aircraft.

    Every field carries a sensible "unknown" default so the UI can render before
    the first packets arrive, rather than special-casing a null state.
    """

    # -- link ----------------------------------------------------------------
    connected: bool = False
    last_heartbeat_s: float | None = None

    # -- mode and arming -----------------------------------------------------
    armed: bool = False
    mode: str = "UNKNOWN"

    # -- position ------------------------------------------------------------
    lat: float | None = None
    lon: float | None = None
    #: Altitude above the launch point. This is what missions and the HUD use.
    relative_alt_m: float | None = None
    #: When the position last arrived, and whether the aircraft says it has landed.
    position_s: float | None = None
    landed_state: int = LANDED_UNKNOWN
    landed_state_s: float | None = None
    #: Altitude above mean sea level.
    amsl_alt_m: float | None = None
    heading_deg: float | None = None
    ground_speed_ms: float | None = None
    airspeed_ms: float | None = None
    climb_rate_ms: float | None = None

    # -- attitude ------------------------------------------------------------
    roll_deg: float | None = None
    pitch_deg: float | None = None
    yaw_deg: float | None = None

    # -- gnss ----------------------------------------------------------------
    gps_fix: GpsFix = GpsFix.NO_GPS
    satellites: int = 0
    #: Horizontal dilution of precision. Below 1.5 is good, above 2.5 is poor.
    hdop: float | None = None

    # -- power ---------------------------------------------------------------
    battery_v: float | None = None
    battery_current_a: float | None = None
    battery_remaining_pct: int | None = None

    # -- mission -------------------------------------------------------------
    mission_current_seq: int | None = None
    mission_total: int | None = None

    # -- transmitter ----------------------------------------------------------
    #: Raw throttle stick reading, and when it arrived.
    throttle_pwm: int | None = None
    throttle_s: float | None = None

    # -- health flags from SYS_STATUS -----------------------------------------
    #: Bitmask of sensors present, enabled, and healthy. Used to check pre-arm.
    sensors_present: int = 0
    sensors_enabled: int = 0
    sensors_healthy: int = 0

    #: Most recent STATUSTEXT lines from the autopilot, newest last.
    messages: list[str] = field(default_factory=list)

    @property
    def sensors_all_healthy(self) -> bool:
        """True when every enabled sensor reports healthy."""
        if self.sensors_enabled == 0:
            return False
        return (self.sensors_enabled & self.sensors_healthy) == self.sensors_enabled

    @property
    def unhealthy_sensor_bits(self) -> int:
        """Bitmask of sensors that are enabled but not healthy."""
        return self.sensors_enabled & ~self.sensors_healthy

    @property
    def battery_v_per_cell(self) -> float | None:
        return None if self.battery_v is None else self.battery_v / BATTERY_CELLS

    @property
    def wind_speed_ms(self) -> float | None:
        """Rough wind estimate from airspeed vs ground speed difference."""
        if self.airspeed_ms is None or self.ground_speed_ms is None:
            return None
        return abs(self.airspeed_ms - self.ground_speed_ms)

    def link_age_s(self, now: float | None = None) -> float | None:
        """Seconds since the last heartbeat, or None if none has arrived."""
        if self.last_heartbeat_s is None:
            return None
        return (time.monotonic() if now is None else now) - self.last_heartbeat_s


#: What it takes to tell where the throttle stick is.
THROTTLE_SETTINGS = ("RC3_MIN", "RC3_MAX", "RC3_DZ", "THR_DZ", "RC3_REVERSED")


def not_airborne_because(state: VehicleState, now: float | None = None) -> str | None:
    """Why the aircraft cannot be taken to be flying, or None if it clearly is.

    Anything unknown or out of date counts as not flying.
    """
    now = time.monotonic() if now is None else now

    def stale(when: float | None) -> bool:
        return when is None or now - when > FRESH_S

    if stale(state.last_heartbeat_s):
        return "nothing has been heard from it recently"
    if not state.armed:
        return "it is not armed"
    if stale(state.landed_state_s) or state.landed_state == LANDED_UNKNOWN:
        return "it has not said whether it is in the air"
    if state.landed_state == LANDED_ON_GROUND:
        return "it is on the ground"
    if stale(state.position_s) or state.relative_alt_m is None:
        return "its height is not known"
    if state.relative_alt_m < AIRBORNE_ALT_M:
        return f"it is only {state.relative_alt_m:.1f} m above where it was armed"
    return None


def throttle_position(
    state: VehicleState, settings: dict[str, float], now: float | None = None
) -> str:
    """"centred", "low", "high" or "unknown", the way ArduCopter works it out.

    In LOITER anything but "centred" makes the aircraft climb or sink.
    """
    now = time.monotonic() if now is None else now
    if state.throttle_pwm is None or state.throttle_s is None or now - state.throttle_s > FRESH_S:
        return "unknown"
    if any(settings.get(name) is None for name in THROTTLE_SETTINGS):
        return "unknown"
    low, high, dead, deadzone, reverse = (settings[name] for name in THROTTLE_SETTINGS)
    off = state.throttle_pwm - (low + high) / 2
    if abs(off) <= deadzone / 1000 * (high - low - dead):
        return "centred"
    return "low" if (off < 0) != bool(reverse) else "high"


def apply_message(state: VehicleState, msg) -> VehicleState:
    """Fold one MAVLink message into ``state``, mutating and returning it.

    Unknown message types are ignored — ArduPilot streams far more than the
    ground station needs, and silently skipping the rest keeps this readable.
    """
    kind = msg.get_type()

    if kind == "HEARTBEAT":
        # Ground stations, companion computers, and antenna trackers all emit
        # HEARTBEAT. Theirs carry base_mode 0, which would read as "the vehicle
        # disarmed" and silently abort a mission. Only the autopilot's heartbeat
        # describes the aircraft.
        if msg.type in _NON_VEHICLE_TYPES:
            return state
        state.connected = True
        state.armed = bool(msg.base_mode & _ARMED_FLAG)
        state.mode = COPTER_MODES.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
        # Last: another thread that sees this time must also see what came with it.
        state.last_heartbeat_s = time.monotonic()

    elif kind == "GLOBAL_POSITION_INT":
        state.lat = msg.lat / 1e7
        state.lon = msg.lon / 1e7
        state.amsl_alt_m = msg.alt / 1000.0
        state.relative_alt_m = msg.relative_alt / 1000.0
        state.position_s = time.monotonic()
        # hdg is centidegrees; 65535 means "unknown".
        state.heading_deg = None if msg.hdg == 65535 else msg.hdg / 100.0

    elif kind == "EXTENDED_SYS_STATE":
        state.landed_state = msg.landed_state
        state.landed_state_s = time.monotonic()

    elif kind == "RC_CHANNELS":
        # 0 and 65535 both mean there is no such channel.
        state.throttle_pwm = msg.chan3_raw if 0 < msg.chan3_raw < 65535 else None
        state.throttle_s = time.monotonic()

    elif kind == "GPS_RAW_INT":
        state.gps_fix = GpsFix(msg.fix_type) if msg.fix_type in _FIX_VALUES else GpsFix.NO_GPS
        state.satellites = msg.satellites_visible
        # eph is HDOP * 100; 65535 means "unknown".
        state.hdop = None if msg.eph in (0, 65535) else msg.eph / 100.0

    elif kind == "ATTITUDE":
        state.roll_deg = _degrees(msg.roll)
        state.pitch_deg = _degrees(msg.pitch)
        state.yaw_deg = _degrees(msg.yaw) % 360.0

    elif kind == "VFR_HUD":
        state.ground_speed_ms = msg.groundspeed
        state.airspeed_ms = msg.airspeed
        state.climb_rate_ms = msg.climb

    elif kind == "SYS_STATUS":
        # voltage_battery is mV and 65535 when unmeasured, current_battery is cA and -1.
        state.battery_v = (
            None if msg.voltage_battery == 65535 else msg.voltage_battery / 1000.0
        )
        state.battery_current_a = (
            None if msg.current_battery == -1 else msg.current_battery / 100.0
        )
        state.battery_remaining_pct = (
            None if msg.battery_remaining == -1 else msg.battery_remaining
        )
        state.sensors_present = msg.onboard_control_sensors_present
        state.sensors_enabled = msg.onboard_control_sensors_enabled
        state.sensors_healthy = msg.onboard_control_sensors_health

    elif kind == "MISSION_CURRENT":
        state.mission_current_seq = msg.seq

    elif kind == "MISSION_COUNT":
        state.mission_total = msg.count

    elif kind == "STATUSTEXT":
        text = msg.text.decode() if isinstance(msg.text, bytes) else msg.text
        state.messages.append(text)
        del state.messages[:-50]  # keep the tail bounded

    return state


_FIX_VALUES = {f.value for f in GpsFix}


def _degrees(radians: float) -> float:
    from math import degrees

    return degrees(radians)
