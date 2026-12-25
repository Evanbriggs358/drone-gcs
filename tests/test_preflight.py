"""Pre-flight gating tests.

The point of this layer is that it refuses to let a bad setup fly, and explains
itself. Both halves are tested: the verdict, and the wording of the reason.
"""

from __future__ import annotations

import time

import pytest

from gcs.link.preflight import SETTINGS, PreflightLimits, Severity, run_preflight
from gcs.link.state import GpsFix, VehicleState


def healthy_state() -> VehicleState:
    return VehicleState(
        connected=True,
        last_heartbeat_s=time.monotonic(),
        armed=False,
        mode="LOITER",
        lat=47.6062,
        lon=-122.3321,
        relative_alt_m=0.0,
        gps_fix=GpsFix.FIX_3D,
        satellites=14,
        hdop=0.9,
        battery_v=25.0,
        battery_remaining_pct=95,
        sensors_present=0x1F,
        sensors_enabled=0x1F,
        sensors_healthy=0x1F,
    )


GOOD_SETTINGS = {
    "CAM1_TYPE": 1, "SERVO9_FUNCTION": 10, "AUTO_OPTIONS": 2, "CAM_AUTO_ONLY": 1,
    "FENCE_ENABLE": 1,
    "RTL_ALT_M": 30, "FENCE_ALT_MAX": 70, "WP_ACC": 2.5, "WP_RADIUS_M": 2,
}


def report(state=None, **kwargs):
    defaults = dict(
        mission_waypoint_count=20,
        companion_ready=True,
        camera_ready=True,
        free_disk_gb=64.0,
        estimated_photos=200,
        settings=GOOD_SETTINGS,
    )
    return run_preflight(state or healthy_state(), **{**defaults, **kwargs})


def find(rep, name):
    return next(c for c in rep.checks if c.name == name)


class TestHappyPath:
    def test_healthy_setup_is_ready(self):
        rep = report()
        assert rep.ready_to_arm, rep.summary()
        assert rep.blockers == []
        assert rep.summary().startswith("Ready to arm")

    def test_every_check_reports_a_detail(self):
        assert all(c.detail for c in report().checks)


class TestGps:
    def test_no_fix_blocks(self):
        state = healthy_state()
        state.gps_fix = GpsFix.NO_FIX
        rep = report(state)
        assert not rep.ready_to_arm
        assert "3D fix" in find(rep, "GPS fix").detail

    def test_too_few_satellites_blocks_and_names_the_count(self):
        state = healthy_state()
        state.satellites = 6
        rep = report(state)
        assert not rep.ready_to_arm
        detail = find(rep, "GPS fix").detail
        assert "6 satellites" in detail and "need 10" in detail

    def test_poor_hdop_blocks_with_a_suggested_action(self):
        state = healthy_state()
        state.hdop = 3.4
        rep = report(state)
        assert not rep.ready_to_arm
        assert "wait for more satellites" in find(rep, "GPS accuracy").detail

    def test_missing_hdop_warns_but_does_not_block(self):
        state = healthy_state()
        state.hdop = None
        rep = report(state)
        assert rep.ready_to_arm
        assert find(rep, "GPS accuracy").severity is Severity.WARNING


class TestBattery:
    def test_low_cell_voltage_blocks(self):
        state = healthy_state()
        state.battery_v = 22.0  # 3.67 V/cell on 6S
        rep = report(state)
        assert not rep.ready_to_arm
        assert "V/cell" in find(rep, "Battery").detail

    @pytest.mark.parametrize("volts, passed, blocks", [
        (25.2, True, False),    # full
        (22.8, True, False),    # half empty: 3.8 V per cell is the least allowed
        (22.7, False, True),
        (21.0, False, True),    # nearly empty. This used to pass, as a full 5-cell battery
        (16.8, False, True),    # a full 4-cell battery fitted by mistake
        (0.0, False, True),
        (26.0, False, True),    # more than six cells can hold, so the reading is wrong
    ])
    def test_the_battery_is_judged_as_six_cells(self, volts, passed, blocks):
        state = healthy_state()
        state.battery_v, state.battery_remaining_pct = volts, None
        check = find(run_preflight(state, mission_waypoint_count=1), "Battery")
        assert (check.passed, check.blocks_launch) == (passed, blocks), check.detail

    def test_healthy_pack_reports_cell_count(self):
        assert "6S" in find(report(), "Battery").detail

    def test_missing_voltage_blocks(self):
        state = healthy_state()
        state.battery_v = None
        assert not report(state).ready_to_arm

    def test_low_percentage_warns_only(self):
        state = healthy_state()
        state.battery_remaining_pct = 40
        rep = report(state)
        assert rep.ready_to_arm
        assert find(rep, "Battery").severity is Severity.WARNING


class TestLink:
    def test_no_heartbeat_blocks(self):
        rep = report(VehicleState())
        assert not rep.ready_to_arm
        assert "No heartbeat" in find(rep, "Telemetry link").detail

    def test_stale_heartbeat_blocks(self):
        state = healthy_state()
        state.last_heartbeat_s = time.monotonic() - 10.0
        rep = report(state)
        assert not rep.ready_to_arm
        assert "ago" in find(rep, "Telemetry link").detail


class TestStaleData:
    """Checks read values the vehicle last reported. Once the link goes quiet
    those are history, not status — showing them green would claim a healthy
    GPS lock for an aircraft that stopped talking minutes ago."""

    def stale(self):
        state = healthy_state()
        state.last_heartbeat_s = time.monotonic() - 300.0
        return report(state)

    @pytest.mark.parametrize("name", ["GPS fix", "GPS accuracy", "Battery", "Arming state"])
    def test_vehicle_derived_checks_stop_reporting_green(self, name):
        check = find(self.stale(), name)
        assert not check.passed
        assert "No recent data" in check.detail

    def test_never_reports_ready(self):
        assert not self.stale().ready_to_arm

    def test_checks_not_derived_from_the_vehicle_still_report(self):
        """Mission, camera, and storage are known locally and stay meaningful."""
        rep = self.stale()
        assert find(rep, "Mission").passed
        assert find(rep, "Camera").passed
        assert find(rep, "Storage").passed

    def test_a_disconnected_vehicle_does_not_look_healthy(self):
        """The specific failure this guards: a panel of green ticks describing
        an aircraft that is switched off."""
        rep = report(VehicleState())
        vehicle_checks = ["GPS fix", "GPS accuracy", "Battery", "Arming state"]
        assert not any(find(rep, name).passed for name in vehicle_checks)


class TestMissionAndPayload:
    def test_no_mission_blocks(self):
        assert not report(mission_waypoint_count=0).ready_to_arm

    def test_already_armed_blocks(self):
        state = healthy_state()
        state.armed = True
        rep = report(state)
        assert not rep.ready_to_arm
        assert "disarm" in find(rep, "Arming state").detail.lower()

    def test_companion_down_blocks(self):
        assert not report(companion_ready=False).ready_to_arm

    def test_camera_down_blocks(self):
        """A mapping flight without a camera is a wasted battery."""
        assert not report(camera_ready=False).ready_to_arm

    def test_insufficient_disk_blocks_and_quantifies(self):
        rep = report(free_disk_gb=0.5, estimated_photos=1000)
        assert not rep.ready_to_arm
        detail = find(rep, "Storage").detail
        assert "0.5 GB free" in detail and "4.9 GB" in detail


class TestSummary:
    def test_summary_names_the_first_blocker(self):
        state = healthy_state()
        state.satellites = 4
        assert "GPS fix" in report(state).summary()

    def test_summary_counts_additional_blockers(self):
        rep = report(VehicleState())
        assert "more)" in rep.summary()

    def test_summary_counts_warnings_when_ready(self):
        state = healthy_state()
        state.hdop = None
        assert "1 warning" in report(state).summary()


class TestLimits:
    def test_thresholds_are_configurable(self):
        state = healthy_state()
        state.satellites = 8
        strict = PreflightLimits(min_satellites=12)
        lenient = PreflightLimits(min_satellites=6)
        assert not report(state, limits=strict).ready_to_arm
        assert report(state, limits=lenient).ready_to_arm


class TestSettings:
    def change(self, **values):
        return report(settings={**GOOD_SETTINGS, **values})

    def test_the_wanted_values_pass_without_warnings(self):
        assert set(GOOD_SETTINGS) == set(SETTINGS)
        assert report().warnings == []

    @pytest.mark.parametrize("name, value, label", [
        ("SERVO9_FUNCTION", 0, "Camera trigger output"),
        ("AUTO_OPTIONS", 1, "Automatic takeoff"),
        ("CAM_AUTO_ONLY", 0, "Photos only in AUTO"),
        ("RTL_ALT_M", 0, "Return height"),
        ("FENCE_ENABLE", 0, "Geofence"),
        ("RTL_ALT_M", 80, "Return height"),  # above the fence ceiling
        ("WP_ACC", 1, "Turning: acceleration"),
        ("WP_RADIUS_M", 5, "Turning: waypoint radius"),
    ])
    def test_a_wrong_or_unread_value_warns_and_names_it(self, name, value, label):
        for reading, words in ((value, f"{name} is {value}"), (None, "could not be read")):
            rep = self.change(**{name: reading})
            check = find(rep, label)
            assert not check.passed and words in check.detail and name in check.detail
            assert check.severity is Severity.WARNING and rep.ready_to_arm

    @pytest.mark.parametrize("value", [0, None])
    def test_no_camera_type_blocks_because_no_photo_would_be_taken(self, value):
        assert not self.change(CAM1_TYPE=value).ready_to_arm

    def test_a_tool_that_does_not_read_settings_is_not_blocked_by_them(self):
        """tools/sitl_capture.py waits for this to pass before it flies the simulator."""
        assert report(settings=None).ready_to_arm
        assert not report(settings={}).ready_to_arm

    def test_other_auto_options_do_not_matter(self):
        assert find(self.change(AUTO_OPTIONS=130), "Automatic takeoff").passed

    def test_return_height_is_shown_for_the_pilot_to_judge(self):
        assert "30 m" in find(report(), "Return height").detail


def test_a_mission_problem_blocks_and_is_explained():
    rep = report(mission_problem="not this survey")
    assert not rep.ready_to_arm
    assert find(rep, "Mission").detail == "not this survey"


def test_a_dark_test_photo_warns_only():
    rep = report(camera_warning="almost black")
    assert rep.ready_to_arm and [c.detail for c in rep.warnings] == ["almost black"]


@pytest.mark.parametrize("bit, name", [(28, "pre-arm"), (16, "Radio receiver"), (2, "Compass")])
def test_an_unhealthy_sensor_is_named_as_mavlink_defines_it(bit, name):
    state = healthy_state()
    state.sensors_enabled |= 1 << bit
    state.sensors_healthy &= ~(1 << bit)
    check = find(report(state), "Sensor health")
    assert not check.passed and name in check.detail
