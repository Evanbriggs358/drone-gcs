"""Survey grid generation.

Turns a survey polygon plus camera and overlap parameters into the flight lines,
waypoints, and predicted photo positions for a mapping mission.

The mission uploaded to the flight controller contains only the **endpoints of
each flight line** — two waypoints per line. Shutter releases are handled by
ArduPilot's ``CAM_TRIGG_DIST``, which fires every N metres of travel. This keeps
the waypoint count low enough to fit comfortably in flight-controller storage
even for large surveys, where one waypoint per photo would not.

Predicted photo positions are still computed here, because they drive flight-time
estimates and the pre-flight coverage preview.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from math import atan2, ceil, cos, degrees, hypot, pi, radians, sin

from .camera import Camera
from .geo import LatLon, LocalFrame, polygon_area_m2, rotate
from .power import Airframe, Battery

Point = tuple[float, float]


class Pattern(str, Enum):
    """Flight pattern. Drives reconstruction quality — see SPEC.md §2.3."""

    #: Single set of parallel lines. Best orthomosaic per minute of flight.
    NADIR = "nadir"
    #: Two perpendicular passes. Roughly double the flight time, dramatically
    #: better 3D reconstruction of vertical surfaces.
    CROSSHATCH = "crosshatch"


@dataclass(frozen=True)
class SurveyParams:
    altitude_m: float
    front_overlap: float = 0.70
    side_overlap: float = 0.70
    ground_speed_ms: float = 8.0
    #: Compass bearing of the flight lines, degrees clockwise from north.
    #: Ignored when ``auto_heading`` is set.
    heading_deg: float = 0.0
    #: Automatically choose the heading that aligns lines with the polygon's
    #: longest axis, minimising the weak edge strips.
    auto_heading: bool = False
    pattern: Pattern = Pattern.NADIR

    #: Keep the lines, the turn overshoot and the hops between lines at least
    #: ``edge_clearance_m`` inside the drawn boundary, which is also the fence.
    #:
    #: Default because a drawn boundary usually means something physical — trees,
    #: wires, a property line — and wind or GPS drift must not carry the aircraft
    #: into it. The cost is thinner coverage at the very edge.
    #:
    #: Set False to give up that spare room: the flight still stays inside, but may
    #: come right up to the edge.
    keep_inside: bool = True
    edge_clearance_m: float = 5.0

    #: Deceleration the aircraft achieves entering a turn. ArduPilot's default
    #: waypoint acceleration is around 2.5 m/s^2.
    turn_accel_ms2: float = 2.5
    #: Radius at which the autopilot considers a waypoint reached and begins
    #: turning, so the aircraft carries on this far past it.
    waypoint_radius_m: float = 2.0
    #: Seconds lost decelerating, turning, and accelerating at each line end.
    turn_penalty_s: float = 6.0

    @property
    def turn_overshoot_m(self) -> float:
        """How far past a line-end waypoint the aircraft actually travels.

        Stopping distance at cruise plus the waypoint acceptance radius. At
        8 m/s this is around 15 m; at 17 m/s nearer 60. Flight lines end this
        much sooner so the overshoot stays inside too.
        """
        return (
            self.ground_speed_ms**2 / (2.0 * self.turn_accel_ms2)
            + self.waypoint_radius_m
        )

    @property
    def clearance_m(self) -> float:
        """How far from the drawn boundary the whole flight must stay."""
        return self.edge_clearance_m if self.keep_inside else 0.0


@dataclass(frozen=True)
class Waypoint:
    lat: float
    lon: float
    alt_m: float


@dataclass
class SurveyPlan:
    waypoints: list[Waypoint]
    photo_points: list[LatLon]
    line_count: int
    path_length_m: float
    duration_s: float
    area_m2: float
    gsd_cm_per_px: float
    photo_spacing_m: float
    line_spacing_m: float
    #: Every line, overshoot and hop between lines keeps the clearance asked for.
    #: Can be False when the area has a notch that a hop would have to cross.
    clear_of_edge: bool = True
    #: The heading actually used, which may differ from the requested one when
    #: auto_heading chose it.
    resolved_heading_deg: float = 0.0
    warnings: list[str] = field(default_factory=list)

    #: Endurance at the planned survey speed, when an aircraft and battery were
    #: supplied. None means no endurance analysis was requested.
    endurance_min: float | None = None
    #: Batteries the mission needs. Above 1.0 means a pack change mid-survey.
    batteries_needed: float | None = None
    #: Speed that would cover the most ground per battery, camera permitting.
    best_survey_speed_ms: float | None = None

    @property
    def photo_count(self) -> int:
        return len(self.photo_points)

    @property
    def area_acres(self) -> float:
        return self.area_m2 / 4046.856

    @property
    def duration_min(self) -> float:
        return self.duration_s / 60.0


def plan_survey(
    polygon: list[LatLon],
    camera: Camera,
    params: SurveyParams,
    airframe: Airframe | None = None,
    battery: Battery | None = None,
) -> SurveyPlan:
    """Build a complete survey plan for a polygon.

    ``polygon`` is an unclosed ring of (lat, lon) vertices, in any winding order.

    Supplying ``airframe`` and ``battery`` adds endurance analysis: how many
    packs the mission needs, and what speed would cover the most ground per
    pack. Without them the plan still reports duration, just not whether the
    aircraft can actually stay up that long.
    """
    if len(polygon) < 3:
        raise ValueError("a survey polygon needs at least 3 vertices")

    frame = LocalFrame.centred_on(polygon)
    local = [frame.to_local(p) for p in polygon]

    line_spacing = camera.line_spacing_m(params.altitude_m, params.side_overlap)
    photo_spacing = camera.photo_spacing_m(params.altitude_m, params.front_overlap)

    heading = (
        optimal_heading_deg(local, line_spacing, params.clearance_m, params.turn_overshoot_m)
        if params.auto_heading
        else params.heading_deg
    )
    headings = [heading]
    if params.pattern is Pattern.CROSSHATCH:
        headings.append(heading + 90.0)

    all_lines: list[tuple[Point, Point]] = []
    for heading in headings:
        all_lines.extend(
            _flight_lines(
                local, heading, line_spacing, params.clearance_m, params.turn_overshoot_m
            )
        )

    waypoints: list[Waypoint] = []
    photo_points: list[LatLon] = []
    for start, end in all_lines:
        for pt in (start, end):
            lat, lon = frame.to_latlon(pt)
            waypoints.append(Waypoint(lat, lon, params.altitude_m))
        photo_points.extend(
            frame.to_latlon(p) for p in _points_along(start, end, photo_spacing)
        )

    path_length = _path_length(all_lines)
    duration = (
        path_length / params.ground_speed_ms
        + len(all_lines) * params.turn_penalty_s
    )

    warnings = _check(camera, params, photo_spacing)
    clear = _keeps_clear(all_lines, local, params.clearance_m, params.turn_overshoot_m)
    if not all_lines:
        warnings.insert(0, NO_ROOM)
    elif not clear:
        warnings.insert(0, NOT_CLEAR)

    endurance = batteries = best_speed = None
    if airframe is not None and battery is not None:
        endurance = airframe.endurance_min(battery, params.ground_speed_ms)
        batteries = (duration / 60.0) / endurance

        shutter_limit = camera.max_ground_speed_ms(
            params.altitude_m, params.front_overlap
        )
        best_speed = min(airframe.best_range_speed_ms(), shutter_limit)

        warnings.extend(
            _check_endurance(params, endurance, batteries, best_speed, airframe, battery)
        )

    return SurveyPlan(
        waypoints=waypoints,
        photo_points=photo_points,
        line_count=len(all_lines),
        path_length_m=path_length,
        duration_s=duration,
        area_m2=polygon_area_m2(local),
        gsd_cm_per_px=camera.gsd_cm_per_px(params.altitude_m),
        photo_spacing_m=photo_spacing,
        line_spacing_m=line_spacing,
        clear_of_edge=clear,
        resolved_heading_deg=heading,
        warnings=warnings,
        endurance_min=endurance,
        batteries_needed=batteries,
        best_survey_speed_ms=best_speed,
    )


def _check_endurance(
    params: SurveyParams,
    endurance_min: float,
    batteries: float,
    best_speed: float,
    airframe: Airframe,
    battery: Battery,
) -> list[str]:
    """Flag missions the aircraft cannot actually complete, and speeds that
    waste endurance."""
    warnings: list[str] = []

    if batteries > 1.0:
        warnings.append(
            f"Mission needs about {batteries:.1f} batteries: "
            f"{params.ground_speed_ms:.0f} m/s gives {endurance_min:.0f} min of "
            f"flight and the survey takes longer. Shrink the area, raise the "
            f"altitude, or plan a pack change."
        )
    elif batteries > 0.8:
        warnings.append(
            f"Little margin: the survey uses about {batteries:.0%} of a battery. "
            "Wind or a cold pack could leave you short."
        )

    # Only worth mentioning if the gain is real rather than rounding.
    gain = airframe.range_km(battery, best_speed) / max(
        airframe.range_km(battery, params.ground_speed_ms), 1e-6
    )
    if gain > 1.10:
        warnings.append(
            f"Flying at {best_speed:.0f} m/s instead of "
            f"{params.ground_speed_ms:.0f} m/s would cover about {gain - 1:.0%} "
            "more ground per battery."
        )

    return warnings


def _check(camera: Camera, params: SurveyParams, photo_spacing: float) -> list[str]:
    """Flag parameter combinations that will quietly produce a bad survey."""
    warnings: list[str] = []

    max_speed = camera.max_ground_speed_ms(params.altitude_m, params.front_overlap)
    if params.ground_speed_ms > max_speed:
        warnings.append(
            f"Ground speed {params.ground_speed_ms:.1f} m/s outruns the shutter "
            f"(max {max_speed:.1f} m/s at this altitude and overlap). Front overlap "
            f"will fall below the requested {params.front_overlap:.0%}."
        )

    if params.pattern is Pattern.NADIR:
        warnings.append(
            "Nadir-only grid: good orthomosaic, weak 3D reconstruction of vertical "
            "surfaces. Use crosshatch if a 3D model is the goal."
        )

    if params.front_overlap < 0.60 or params.side_overlap < 0.60:
        warnings.append(
            "Overlap below 60% frequently causes reconstruction holes over "
            "low-texture ground such as grass, water, or fresh asphalt."
        )

    if params.keep_inside:
        warnings.append(
            f"The flight, turns included, stays at least {params.clearance_m:.0f} m inside "
            f"the fence. Lines end {params.clearance_m + params.turn_overshoot_m:.0f} m or "
            "more from the edge, so coverage thins at the very perimeter."
        )
    else:
        warnings.append(
            "The flight stays inside the fence but may come right up to it, so wind or "
            "GPS drift could set the fence off."
        )
    # This grows with the square of speed, so a fast survey of a small area can
    # lose most of it.
    if params.turn_overshoot_m > 40.0:
        warnings.append(
            f"At {params.ground_speed_ms:.0f} m/s the aircraft needs "
            f"{params.turn_overshoot_m:.0f} m to turn around, so a wide "
            "strip of the boundary goes unflown. Slow down to reclaim it."
        )

    return warnings


NO_ROOM = (
    "This area is too small to survey at this speed. Draw a larger area or fly slower."
)
NOT_CLEAR = (
    "Between two lines the drone would pass too close to the edge, or outside it. "
    "Try another line direction, or split the area into two surveys."
)


def _flight_lines(
    polygon: list[Point], heading_deg: float, spacing: float, clearance: float,
    overshoot: float,
) -> list[tuple[Point, Point]]:
    """Parallel lines at ``heading_deg`` clipped to the polygon, in serpentine order.

    Each line and the overshoot past both its ends stay ``clearance`` from every edge.

    Works by rotating the polygon so the lines become horizontal, sweeping
    horizontal scanlines across it, then rotating the results back.
    """
    angle = radians(heading_deg)
    rotated = [rotate(p, -angle) for p in polygon]

    ys = [p[1] for p in rotated]
    y_min, y_max = min(ys), max(ys)

    lines: list[tuple[Point, Point]] = []
    # Start half a spacing in, so the covered strip is centred on the polygon.
    y = y_min + spacing / 2.0
    flip = False
    while y <= y_max:
        for x0, x1 in _clear_spans(rotated, y, clearance):
            start, end = x0 + overshoot, x1 - overshoot
            # Where the polygon is too narrow the line disappears entirely —
            # correct, since there is no room to fly it and still turn.
            if end - start < 1.0:
                continue
            a, b = (start, y), (end, y)
            if flip:
                a, b = b, a
            lines.append((rotate(a, angle), rotate(b, angle)))
        flip = not flip
        y += spacing

    return lines


def _scanline_spans(polygon: list[Point], y: float) -> list[tuple[float, float]]:
    """X-intervals where the horizontal line at ``y`` lies inside the polygon.

    Handles concave polygons, which produce more than one span per scanline.
    """
    crossings: list[float] = []
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if y1 == y2:
            continue  # horizontal edge contributes no crossing
        # Half-open test, so a vertex shared by two edges is counted once.
        if (y1 <= y < y2) or (y2 <= y < y1):
            crossings.append(x1 + (y - y1) / (y2 - y1) * (x2 - x1))

    crossings.sort()
    return [
        (crossings[i], crossings[i + 1])
        for i in range(0, len(crossings) - 1, 2)
        if crossings[i + 1] > crossings[i]
    ]


def _clear_spans(
    polygon: list[Point], y: float, clearance: float
) -> list[tuple[float, float]]:
    """The parts of the horizontal line at ``y`` that are inside the polygon and at
    least ``clearance`` from every edge of it."""
    spans = _scanline_spans(polygon, y)
    if clearance <= 0:
        return spans
    for i, start in enumerate(polygon):
        near = _near_edge(start, polygon[(i + 1) % len(polygon)], y, clearance)
        if near is None:
            continue
        spans = [
            part
            for x0, x1 in spans
            for part in ((x0, min(x1, near[0])), (max(x0, near[1]), x1))
            if part[1] > part[0]
        ]
    return spans


def _near_edge(p: Point, q: Point, y: float, reach: float) -> tuple[float, float] | None:
    """Where the horizontal line at ``y`` is within ``reach`` of the edge from p to q.

    The region around an edge is convex, so it is always one unbroken stretch.
    """
    found: list[float] = []
    for x, end_y in (p, q):  # the round ends
        across = reach**2 - (y - end_y) ** 2
        if across > 0:
            found += [x - across**0.5, x + across**0.5]
    length = hypot(q[0] - p[0], q[1] - p[1])
    if length > 0:  # the straight sides
        ux, uy = (q[0] - p[0]) / length, (q[1] - p[1]) / length
        low, high = float("-inf"), float("inf")
        # Along the edge from 0 to its length, and across it from -reach to reach.
        for slope, offset, least, most in (
            (ux, (y - p[1]) * uy, 0.0, length),
            (uy, -(y - p[1]) * ux, -reach, reach),
        ):
            if abs(slope) < 1e-9:
                if not least < offset < most:
                    low, high = 1.0, 0.0
                continue
            a, b = sorted(((least - offset) / slope, (most - offset) / slope))
            low, high = max(low, p[0] + a), min(high, p[0] + b)
        if low < high:
            found += [low, high]
    return (min(found), max(found)) if found else None


def _keeps_clear(
    lines: list[tuple[Point, Point]], polygon: list[Point], clearance: float,
    overshoot: float,
) -> bool:
    """Whether the hops between lines, and the overshoots, stay clear of every edge."""
    overshoot -= 0.01  # it may end exactly on the limit, which rounding would fail
    legs = []
    for i, (start, end) in enumerate(lines):
        length = hypot(end[0] - start[0], end[1] - start[1])
        ox = (end[0] - start[0]) / length * overshoot
        oy = (end[1] - start[1]) / length * overshoot
        legs.append(((start[0] - ox, start[1] - oy), (end[0] + ox, end[1] + oy)))
        if i + 1 < len(lines):
            legs.append((end, lines[i + 1][0]))
            legs.append((legs[-2][1], lines[i + 1][0]))  # coming back from the overshoot
    return all(
        _segment_gap(a, b, p, polygon[(i + 1) % len(polygon)]) > max(clearance - 0.01, 0.0)
        for a, b in legs
        for i, p in enumerate(polygon)
    )


def _segment_gap(a: Point, b: Point, p: Point, q: Point) -> float:
    """Shortest distance between two straight pieces. Zero if they cross."""

    def side(o: Point, m: Point, n: Point) -> float:
        return (m[0] - o[0]) * (n[1] - o[1]) - (m[1] - o[1]) * (n[0] - o[0])

    def from_point(c: Point, m: Point, n: Point) -> float:
        dx, dy = n[0] - m[0], n[1] - m[1]
        square = dx * dx + dy * dy
        t = ((c[0] - m[0]) * dx + (c[1] - m[1]) * dy) / square if square else 0.0
        t = max(0.0, min(1.0, t))
        return hypot(c[0] - m[0] - t * dx, c[1] - m[1] - t * dy)

    if side(a, b, p) * side(a, b, q) < 0 and side(p, q, a) * side(p, q, b) < 0:
        return 0.0
    return min(from_point(a, p, q), from_point(b, p, q),
               from_point(p, a, b), from_point(q, a, b))


def _points_along(start: Point, end: Point, spacing: float) -> list[Point]:
    """Evenly spaced points from ``start`` to ``end`` inclusive of the start."""
    length = hypot(end[0] - start[0], end[1] - start[1])
    if length == 0 or spacing <= 0:
        return [start]

    steps = int(ceil(length / spacing))
    bearing = atan2(end[1] - start[1], end[0] - start[0])
    dx, dy = cos(bearing) * spacing, sin(bearing) * spacing
    return [(start[0] + dx * i, start[1] + dy * i) for i in range(steps + 1)]


def _path_length(lines: list[tuple[Point, Point]]) -> float:
    """Total flown distance: along every line, plus the transits between them."""
    total = 0.0
    previous_end: Point | None = None
    for start, end in lines:
        if previous_end is not None:
            total += hypot(start[0] - previous_end[0], start[1] - previous_end[1])
        total += hypot(end[0] - start[0], end[1] - start[1])
        previous_end = end
    return total


def optimal_heading_deg(
    polygon: list[Point], line_spacing: float, clearance: float, overshoot: float
) -> float:
    """Heading that maximises total flight-line coverage after the inset.

    One whose hops between lines stay clear of the edge always beats one whose do not.

    Tries every integer heading from 0 to 179 and picks the one where the
    actual flight lines — clipped to the polygon and kept clear of its edges —
    cover the most total length.  Total covered area is proportional to total
    line length times line spacing, so maximising line length maximises
    coverage.
    """
    best = (False, -1.0, 0.0)
    for deg in range(180):
        lines = _flight_lines(polygon, float(deg), line_spacing, clearance, overshoot)
        total = sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in lines)
        if best[0] and total <= best[1]:
            continue  # it could not win, so skip the slower check
        clear = bool(lines) and _keeps_clear(lines, polygon, clearance, overshoot)
        if (clear, total) > best[:2]:
            best = (clear, total, float(deg))
    return best[2]
