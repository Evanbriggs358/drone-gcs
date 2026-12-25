"""Pre-flight checks that gate the launch button.

The old workflow was a sequence of SSH commands with no verdict at the end — you
found out something was wrong by watching the aircraft misbehave. This module
produces a single answer to "is it safe to arm?", and when the answer is no, says
why in language that points at the fix.

Every failure message names the actual measured value. "GPS: 6 satellites, need
10" is actionable; "GPS check failed" is not.

Pure logic over a :class:`~gcs.link.state.VehicleState` snapshot — no I/O, fully
testable without an aircraft.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum

from .state import BATTERY_CELLS, VehicleState


class Severity(str, Enum):
    #: Must pass. The launch button stays disabled.
    BLOCKING = "blocking"
    #: Flight is possible but the data or the margin will suffer.
    WARNING = "warning"


@dataclass(frozen=True)
class Check:
    name: str
    passed: bool
    detail: str
    severity: Severity = Severity.BLOCKING

    @property
    def blocks_launch(self) -> bool:
        return not self.passed and self.severity is Severity.BLOCKING


@dataclass(frozen=True)
class PreflightReport:
    checks: list[Check]

    @property
    def ready_to_arm(self) -> bool:
        return not any(c.blocks_launch for c in self.checks)

    @property
    def blockers(self) -> list[Check]:
        return [c for c in self.checks if c.blocks_launch]

    @property
    def warnings(self) -> list[Check]:
        return [c for c in self.checks if not c.passed and not c.blocks_launch]

    def summary(self) -> str:
        if self.ready_to_arm:
            warned = len(self.warnings)
            suffix = f" ({warned} warning{'s' if warned != 1 else ''})" if warned else ""
            return f"Ready to arm{suffix}"
        blockers = self.blockers
        first = blockers[0]
        extra = f" (+{len(blockers) - 1} more)" if len(blockers) > 1 else ""
        return f"Not ready — {first.name}: {first.detail}{extra}"


@dataclass(frozen=True)
class PreflightLimits:
    """Thresholds. Defaults are deliberately conservative for survey work."""

    max_link_age_s: float = 3.0
    min_satellites: int = 10
    max_hdop: float = 2.0
    #: A 6S pack at 3.8 V/cell is around 50% charge — too low to start a survey.
    min_cell_voltage: float = 3.8
    #: A full cell is 4.2 V. More means another battery, or a wrong reading.
    max_cell_voltage: float = 4.25
    #: Below this, a full-length mission will not finish.
    min_battery_pct: int = 60


def run_preflight(
    state: VehicleState,
    *,
    mission_waypoint_count: int = 0,
    mission_problem: str | None = None,
    mission_matches: str = "this plan",
    companion_ready: bool = True,
    companion_detail: str = "",
    camera_ready: bool = True,
    camera_detail: str = "",
    camera_warning: str | None = None,
    free_disk_gb: float | None = None,
    estimated_photos: int = 0,
    settings: Mapping[str, float | None] | None = None,
    aircraft: str | None = None,
    limits: PreflightLimits | None = None,
) -> PreflightReport:
    """Evaluate every gate and return a single verdict.

    ``mission_problem`` says why the mission stored on the aircraft is not the one
    to fly. ``settings`` holds the parameters in :data:`SETTINGS` as read from the
    aircraft, with None for any that did not answer. Leave it out only where they were
    deliberately not read; the checks on them are then skipped. ``aircraft`` is
    "real", "simulator" or "unknown"; leave it out to skip that check.
    """
    limits = limits or PreflightLimits()
    checks: list[Check] = []

    if aircraft is not None:
        checks.append(_check_aircraft(aircraft))
    checks.append(_check_link(state, limits))

    # Everything below reads values the vehicle last reported. If the link has
    # gone quiet those values are history, not status, and showing them green
    # would say "GPS fine" about an aircraft that stopped talking minutes ago.
    age = state.link_age_s()
    stale = age is None or age > limits.max_link_age_s

    if stale:
        for name in ("GPS fix", "GPS accuracy", "Battery", "Arming state"):
            checks.append(
                Check(name, False, "No recent data — the vehicle is not reporting")
            )
    else:
        checks.append(_check_gps(state, limits))
        checks.append(_check_hdop(state, limits))
        checks.append(_check_battery(state, limits))
        checks.append(_check_not_armed(state))
    checks.append(_check_mission(mission_waypoint_count, mission_problem, mission_matches))
    checks.append(
        Check(
            "Companion computer",
            companion_ready,
            companion_detail or ("Pi service responding" if companion_ready else "Pi service not responding"),
        )
    )
    checks.append(
        Check(
            "Camera",
            camera_ready,
            camera_detail or ("Camera detected" if camera_ready else "Camera not detected"),
        )
    )
    if camera_warning:
        checks.append(Check("Test photo", False, camera_warning, Severity.WARNING))
    if settings is not None:
        checks.extend(_check_settings(settings))
    checks.append(_check_disk(free_disk_gb, estimated_photos))
    if not stale:
        checks.append(_check_sensor_health(state))

    return PreflightReport(checks)


def _check_aircraft(aircraft: str) -> Check:
    if aircraft == "real":
        return Check("Real or simulated", True, "Real: the flight controller says it is "
                     "not a simulator")
    if aircraft == "simulator":
        return Check("Real or simulated", False, "Simulated. These results describe a "
                     "simulation, not your drone", Severity.WARNING)
    return Check("Real or simulated", False, "Unknown: the flight controller has not said "
                 "whether it is real or a simulator. Treat it as real", Severity.WARNING)


def _check_link(state: VehicleState, limits: PreflightLimits) -> Check:
    age = state.link_age_s()
    if age is None:
        return Check("Telemetry link", False, "No heartbeat received from the flight controller")
    if age > limits.max_link_age_s:
        return Check("Telemetry link", False, f"Last heartbeat {age:.1f} s ago")
    return Check("Telemetry link", True, f"Heartbeat {age:.1f} s ago, mode {state.mode}")


def _check_gps(state: VehicleState, limits: PreflightLimits) -> Check:
    if not state.gps_fix.is_usable:
        return Check("GPS fix", False, f"{state.gps_fix.name} — need a 3D fix or better")
    if state.satellites < limits.min_satellites:
        return Check(
            "GPS fix",
            False,
            f"{state.satellites} satellites, need {limits.min_satellites}",
        )
    return Check("GPS fix", True, f"{state.gps_fix.name}, {state.satellites} satellites")


def _check_hdop(state: VehicleState, limits: PreflightLimits) -> Check:
    if state.hdop is None:
        return Check("GPS accuracy", False, "HDOP not reported", Severity.WARNING)
    if state.hdop > limits.max_hdop:
        return Check(
            "GPS accuracy",
            False,
            f"HDOP {state.hdop:.1f}, want below {limits.max_hdop:.1f} — "
            "wait for more satellites or move away from obstructions",
        )
    return Check("GPS accuracy", True, f"HDOP {state.hdop:.1f}")


def _check_battery(state: VehicleState, limits: PreflightLimits) -> Check:
    if state.battery_v is None:
        return Check("Battery", False, "No battery voltage reported")

    per_cell = state.battery_v_per_cell
    if per_cell > limits.max_cell_voltage:
        return Check(
            "Battery",
            False,
            f"{state.battery_v:.1f} V is too high for a {BATTERY_CELLS}-cell battery. Either it is "
            "a different battery, or the voltage reading is wrong, and then the low-battery "
            "return would come too late",
        )
    if per_cell < limits.min_cell_voltage:
        return Check(
            "Battery",
            False,
            f"{state.battery_v:.1f} V ({per_cell:.2f} V/cell) — below "
            f"{limits.min_cell_voltage:.2f} V/cell, not enough for a survey",
        )
    if (
        state.battery_remaining_pct is not None
        and state.battery_remaining_pct < limits.min_battery_pct
    ):
        return Check(
            "Battery",
            False,
            f"{state.battery_remaining_pct}% remaining, want {limits.min_battery_pct}%+",
            Severity.WARNING,
        )
    return Check(
        "Battery",
        True,
        f"{state.battery_v:.1f} V ({BATTERY_CELLS}S, {per_cell:.2f} V/cell)",
    )


def _check_not_armed(state: VehicleState) -> Check:
    if state.armed:
        return Check("Arming state", False, "Already armed — disarm before uploading a mission")
    return Check("Arming state", True, "Disarmed")


def _check_mission(waypoint_count: int, problem: str | None, matches: str) -> Check:
    if problem:
        return Check("Mission", False, problem)
    if waypoint_count <= 0:
        return Check("Mission", False, "No mission on the aircraft")
    return Check(
        "Mission", True, f"{waypoint_count} waypoints on the aircraft, matching {matches}"
    )


#: Bits of MAV_SYS_STATUS_SENSOR.
_SENSOR_NAMES = {
    0: "Gyro", 1: "Accelerometer", 2: "Compass", 3: "Barometer", 5: "GPS",
    6: "Optical flow", 8: "Rangefinder", 15: "Motor outputs", 16: "Radio receiver",
    17: "Gyro 2", 18: "Accelerometer 2", 19: "Compass 2",
    20: "Geofence", 21: "Position estimate (AHRS)", 22: "Terrain data", 24: "Logging",
    25: "Battery", 28: "ArduPilot's own pre-arm checks (see its messages for why)",
}


def _check_sensor_health(state: VehicleState) -> Check:
    if state.sensors_enabled == 0:
        return Check(
            "Sensor health", False,
            "No sensor data received yet", Severity.WARNING,
        )
    if state.sensors_all_healthy:
        return Check("Sensor health", True, "All sensors healthy")

    unhealthy = state.unhealthy_sensor_bits
    names = []
    for bit, name in _SENSOR_NAMES.items():
        if unhealthy & (1 << bit):
            names.append(name)
    if not names:
        names.append(f"bits 0x{unhealthy:04x}")
    return Check(
        "Sensor health", False,
        f"Unhealthy: {', '.join(names)} — ArduPilot will refuse to arm",
    )


#: Acceleration and waypoint radius the planner assumes when it leaves room to turn.
PLANNED_ACCEL_MSS = 2.5
PLANNED_RADIUS_M = 2.0

#: Every parameter these checks read. ArduCopter 4.7 names and units.
SETTINGS = (
    "CAM1_TYPE", "SERVO9_FUNCTION", "AUTO_OPTIONS", "CAM_AUTO_ONLY",
    "FENCE_ENABLE", "RTL_ALT_M", "FENCE_ALT_MAX", "WP_ACC", "WP_RADIUS_M",
)


def _check_settings(values: Mapping[str, float | None]) -> list[Check]:
    """Only what stops every photo blocks launch. The rest is reported as a warning."""

    def check(label, name, ok, good, bad, severity=Severity.WARNING) -> Check:
        value = values.get(name)
        if value is None:
            return Check(label, False, f"{name} could not be read from the flight "
                         f"controller. {bad}", severity)
        if not ok(value):
            return Check(label, False, f"{name} is {value:g}. {bad}", severity)
        return Check(label, True, f"{name} is {value:g}{good}")

    ceiling = values.get("FENCE_ALT_MAX")
    return [
        check("Camera trigger", "CAM1_TYPE", lambda v: v == 1, "",
              "It must be 1, or the aircraft never asks for a photo", Severity.BLOCKING),
        check("Camera trigger output", "SERVO9_FUNCTION", lambda v: v == 10, "",
              "It should be 10 (camera trigger)"),
        check("Automatic takeoff", "AUTO_OPTIONS", lambda v: int(v) & 2,
              ", so AUTO can take off without raising the throttle",
              "It should include 2, or AUTO waits on the ground until the throttle is raised"),
        check("Photos only in AUTO", "CAM_AUTO_ONLY", lambda v: v == 1, "",
              "It should be 1 for a survey, or an early RTL keeps taking photos (0 is "
              "right only for the walk test)"),
        check("Geofence", "FENCE_ENABLE", lambda v: v == 1, "",
              "It should be 1, or nothing stops the aircraft leaving the survey area. "
              "Upload the mission again"),
        check("Return height", "RTL_ALT_M",
              lambda v: v > 0 and (ceiling is None or v < ceiling),
              " m. Make sure that clears the tallest obstacle",
              "It should be above the tallest obstacle and below the fence ceiling"
              + ("" if ceiling is None else f" ({ceiling:g} m)")),
        check("Turning: acceleration", "WP_ACC", lambda v: v >= PLANNED_ACCEL_MSS, " m/s/s",
              f"The plan assumes {PLANNED_ACCEL_MSS:g} or more, so turns may need more "
              "room than planned"),
        check("Turning: waypoint radius", "WP_RADIUS_M", lambda v: v <= PLANNED_RADIUS_M, " m",
              f"The plan assumes {PLANNED_RADIUS_M:g} or less, so corners may be cut"),
    ]


def _check_disk(free_gb: float | None, estimated_photos: int) -> Check:
    if free_gb is None:
        return Check("Storage", False, "Free space on the Pi unknown", Severity.WARNING)

    # 12 MP JPEGs at quality 95 run around 5 MB.
    needed_gb = estimated_photos * 5 / 1024
    if free_gb < needed_gb:
        return Check(
            "Storage",
            False,
            f"{free_gb:.1f} GB free, mission needs about {needed_gb:.1f} GB "
            f"for {estimated_photos} photos",
        )
    return Check("Storage", True, f"{free_gb:.1f} GB free, mission needs about {needed_gb:.1f} GB")
