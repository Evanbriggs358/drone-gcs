"""Geofence tests.

The property that matters is enclosure: every waypoint the aircraft will fly
must sit inside the fence, with room for the overshoot at the end of each line.
A fence that clips a normal survey is worse than none, because it aborts good
missions and teaches the pilot to switch it off.
"""

from __future__ import annotations

from math import hypot

import pytest

from gcs.link.fence import (
    build_fence,
    contains,
    diff_fence,
)
from gcs.planning import PI_CAMERA_MODULE_3 as CAM
from gcs.planning import Pattern, SurveyParams, plan_survey
from gcs.planning.geo import LocalFrame, haversine_m

ORIGIN = (47.6062, -122.3321)


def square(side_m: float) -> list[tuple[float, float]]:
    frame = LocalFrame(*ORIGIN)
    h = side_m / 2.0
    return [frame.to_latlon(p) for p in ((-h, -h), (h, -h), (h, h), (-h, h))]


def l_shape(side_m: float) -> list[tuple[float, float]]:
    """A concave boundary — the shape you draw to route around an obstacle."""
    frame = LocalFrame(*ORIGIN)
    s, h = side_m, side_m / 2.0
    return [frame.to_latlon(p) for p in ((0, 0), (s, 0), (s, h), (h, h), (h, s), (0, s))]


class TestStayInsideTheBoundary:
    """The requirement when a boundary traces trees or wires: every part of the
    flight, turn overshoot included, must remain within the drawn shape."""

    def test_all_waypoints_land_inside_the_drawn_boundary(self):
        polygon = square(300.0)
        plan = plan_survey(
            polygon, CAM, SurveyParams(altitude_m=80.0, ground_speed_ms=8.0)
        )
        fence = build_fence(polygon, max_altitude_m=110.0)

        outside = [w for w in plan.waypoints if not contains(fence, (w.lat, w.lon))]
        assert not outside, f"{len(outside)} waypoints outside the drawn boundary"

    def test_photo_positions_stay_inside_too(self):
        polygon = square(300.0)
        plan = plan_survey(polygon, CAM, SurveyParams(altitude_m=80.0))
        fence = build_fence(polygon, max_altitude_m=110.0)
        assert all(contains(fence, p) for p in plan.photo_points)

    def test_lines_stop_short_by_the_turn_overshoot(self):
        """Waypoints on the edge would still overshoot past it while turning."""
        params = SurveyParams(altitude_m=80.0, ground_speed_ms=8.0)
        assert params.turn_overshoot_m > 10.0

        polygon = square(300.0)
        plan = plan_survey(polygon, CAM, params)
        fence = build_fence(polygon, max_altitude_m=110.0)

        # Every waypoint should clear the boundary by roughly the overshoot.
        clearance = min(
            haversine_m((w.lat, w.lon), v)
            for w in plan.waypoints
            for v in fence.vertices
        )
        assert clearance > 5.0

    def test_faster_flight_is_held_further_from_the_edge(self):
        """Stopping distance goes as the square of speed."""
        slow = SurveyParams(altitude_m=80.0, ground_speed_ms=5.0)
        fast = SurveyParams(altitude_m=80.0, ground_speed_ms=15.0)
        assert fast.turn_overshoot_m > 3 * slow.turn_overshoot_m

    def test_a_fast_survey_of_a_small_area_is_warned_about(self):
        plan = plan_survey(
            square(400.0), CAM,
            SurveyParams(altitude_m=80.0, ground_speed_ms=17.0),
        )
        assert any("turn around" in w for w in plan.warnings)

    def test_concave_boundary_keeps_its_notch(self):
        """A hull would fill in the gap drawn to avoid an obstacle."""
        polygon = l_shape(300.0)
        fence = build_fence(polygon, max_altitude_m=110.0)
        assert fence.vertex_count == len(polygon)

        # The excluded quadrant must remain outside the fence.
        frame = LocalFrame(*ORIGIN)
        excluded = frame.to_latlon((220.0, 220.0))
        assert not contains(fence, excluded)

    def test_flight_avoids_the_excluded_quadrant(self):
        polygon = l_shape(300.0)
        plan = plan_survey(polygon, CAM, SurveyParams(altitude_m=80.0))
        fence = build_fence(polygon, max_altitude_m=110.0)
        assert all(contains(fence, (w.lat, w.lon)) for w in plan.waypoints)

    @pytest.mark.parametrize("keep_inside", [True, False])
    def test_a_one_line_survey_fits_its_fence(self, keep_inside):
        frame = LocalFrame(*ORIGIN)
        strip = [frame.to_latlon(p) for p in ((0, 0), (120, 0), (120, 24), (0, 24))]
        plan = plan_survey(strip, CAM, SurveyParams(
            altitude_m=30.0, ground_speed_ms=4.0, side_overlap=0.5, heading_deg=0.0,
            keep_inside=keep_inside))
        fence = build_fence(strip, max_altitude_m=60.0)
        assert plan.line_count == 1 and plan.clear_of_edge
        assert all(contains(fence, (w.lat, w.lon)) for w in plan.waypoints)


# -- how close the whole flight comes to the edge -------------------------------


def slanted(_size):
    """Nothing in it is parallel to anything else."""
    frame = LocalFrame(*ORIGIN)
    return [frame.to_latlon(p) for p in ((0, 0), (190, 35), (150, 160), (20, 120))]


def triangle(size):
    frame = LocalFrame(*ORIGIN)
    return [frame.to_latlon(p) for p in ((0, 0), (size, 0), (size * 0.3, size * 0.8))]


def closest_to_edge(polygon, plan, overshoot):
    """Walk the flight in half-metre steps, overshoots included. Negative is outside."""
    frame = LocalFrame.centred_on(polygon)
    corners = [frame.to_local(p) for p in polygon]
    edges = list(zip(corners, corners[1:] + corners[:1]))
    fence = build_fence(polygon, 100.0)

    def gap(x, y):
        best = float("inf")
        for (x1, y1), (x2, y2) in edges:
            dx, dy = x2 - x1, y2 - y1
            t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
            best = min(best, hypot(x - x1 - t * dx, y - y1 - t * dy))
        return best if contains(fence, frame.to_latlon((x, y))) else -best

    points = [frame.to_local((w.lat, w.lon)) for w in plan.waypoints]
    closest = float("inf")
    for i, (a, b) in enumerate(zip(points, points[1:])):
        length, extra = hypot(b[0] - a[0], b[1] - a[1]), 0 if i % 2 else overshoot
        steps = int(2 * (length + 2 * extra)) + 1
        for n in range(steps + 1):
            along = (n / steps * (length + 2 * extra) - extra) / length
            closest = min(closest, gap(a[0] + (b[0] - a[0]) * along, a[1] + (b[1] - a[1]) * along))
        if i % 2 == 0 and i + 2 < len(points):  # swinging back from the overshoot
            tip = [b[k] + (b[k] - a[k]) / length * overshoot for k in (0, 1)]
            onto = points[i + 2]
            for n in range(201):
                closest = min(closest, gap(*(tip[k] + (onto[k] - tip[k]) * n / 200 for k in (0, 1))))
    return closest


@pytest.mark.parametrize("speed", [4.0, 8.0])
@pytest.mark.parametrize("pattern", list(Pattern))
@pytest.mark.parametrize("heading", [None, 0.0, 37.0, 90.0])
@pytest.mark.parametrize("shape", [square, l_shape, slanted, triangle])
def test_lines_and_turns_stay_5_m_inside(shape, heading, pattern, speed):
    polygon = shape(200.0)
    params = SurveyParams(
        altitude_m=40.0, ground_speed_ms=speed, side_overlap=0.6, pattern=pattern,
        heading_deg=heading or 0.0, auto_heading=heading is None)
    plan = plan_survey(polygon, CAM, params)
    closest = closest_to_edge(polygon, plan, params.turn_overshoot_m)
    assert plan.waypoints
    if plan.clear_of_edge:
        assert closest > 4.9, "a plan that comes closer must say so"
    else:
        assert closest < 5.0, "a plan that keeps clear must not be turned down"
    if shape is not l_shape:  # with no notch there is always a way
        assert closest > 4.9


def test_without_the_spare_room_it_still_stays_inside():
    params = SurveyParams(altitude_m=40.0, ground_speed_ms=4.0, keep_inside=False)
    plan = plan_survey(slanted(0), CAM, params)
    assert plan.clear_of_edge
    assert -0.01 < closest_to_edge(slanted(0), plan, params.turn_overshoot_m) < 4


def test_an_area_with_no_room_says_so():
    plan = plan_survey(square(12.0), CAM, SurveyParams(altitude_m=30.0, ground_speed_ms=4.0))
    assert plan.waypoints == [] and any("too small" in w for w in plan.warnings)


class TestGeometry:
    def test_a_point_well_outside_is_not_contained(self):
        fence = build_fence(square(200.0), 100.0)
        frame = LocalFrame(*ORIGIN)
        assert not contains(fence, frame.to_latlon((5000.0, 5000.0)))

    def test_the_centre_is_contained(self):
        fence = build_fence(square(200.0), 100.0)
        assert contains(fence, ORIGIN)

    def test_altitude_ceiling_is_carried(self):
        assert build_fence(square(200.0), 137.0).max_altitude_m == 137.0


class TestValidation:
    def test_too_few_waypoints_is_rejected(self):
        with pytest.raises(ValueError, match="at least 3"):
            build_fence([ORIGIN, (47.61, -122.33)], 100.0)


class TestReadback:
    def test_identical_fence_has_no_differences(self):
        fence = build_fence(square(200.0), 100.0)
        assert diff_fence(fence, fence.vertices) == []

    def test_missing_vertex_is_caught(self):
        fence = build_fence(square(200.0), 100.0)
        problems = diff_fence(fence, fence.vertices[:-1])
        assert any("Vertex count" in p for p in problems)

    def test_a_moved_vertex_is_caught(self):
        """A fence stored in the wrong place is a fence around the wrong ground."""
        fence = build_fence(square(200.0), 100.0)
        corrupted = list(fence.vertices)
        corrupted[0] = (corrupted[0][0] + 0.001, corrupted[0][1])
        assert any("Vertex 0" in p for p in diff_fence(fence, corrupted))

    def test_float_rounding_does_not_trip_the_diff(self):
        fence = build_fence(square(200.0), 100.0)
        jittered = [(lat + 1e-8, lon - 1e-8) for lat, lon in fence.vertices]
        assert diff_fence(fence, jittered) == []
