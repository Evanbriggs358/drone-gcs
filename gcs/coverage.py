"""Coverage analysis: did the flight actually photograph everything?

OpenDroneMap reports overlap, but only after a reconstruction that takes hours.
By then you have driven home. This works directly from the capture manifest or
the photos' own geotags, so it can answer the question **while you are still at
the site and can re-fly**.

A point on the ground needs to appear in several photos to be reconstructed at
all. Somewhere seen once or twice becomes a hole in the model, and the usual
causes are mundane: a dropped trigger, a gust pushing the aircraft off line, a
battery swap that lost a strip.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field, replace
from math import atan2, cos, degrees, hypot, radians, sin
from pathlib import Path

from .companion.sessions import read_records
from .planning.camera import Camera
from .planning.geo import LatLon, LocalFrame

#: Photos that must see a point before it reconstructs reliably. Below three,
#: structure-from-motion has too little to triangulate against.
MIN_PHOTOS_FOR_RECONSTRUCTION = 3

#: Share of the survey area that must be seen by that many photos. Complete
#: test surveys at 60% overlap or more scored 99 to 100%, and at 50% 92 to 100%.
#: At 50%, losing one photo in ten at random dropped that to between 77 and 91%.
MIN_AREA_FRACTION = 0.90

#: More missed triggers than this fails whatever the area says. At 70% overlap,
#: losing every second photo still leaves most ground seen three times, but
#: neighbouring photos then overlap only 40%, too little to match reliably.
MAX_MISSED_FRACTION = 0.20

#: More of the survey area than this with no photo at all fails: about two cells
#: of the default grid, allowing for one lost to drift at the edge.
MAX_UNSEEN_M2 = 150.0

#: Above this share of triggers away from the planned route, the saved plan is
#: taken to be for another survey. Some are normal, on the way from take-off.
MAX_OFF_PLAN_FRACTION = 0.20

#: How far to look for the photos round a point, in footprints. See _score_area.
NEARBY = 1.5


@dataclass(frozen=True)
class PhotoFootprint:
    """The patch of ground one photo covers, in local metres."""

    centre_x: float
    centre_y: float
    half_width: float   # across track
    half_height: float  # along track
    yaw_deg: float

    def contains(self, x: float, y: float) -> bool:
        """Is a local-frame point inside this footprint?

        The footprint is a rectangle rotated by the camera's heading, so the
        test rotates the point into the photo's own frame rather than rotating
        the rectangle.
        """
        angle = radians(-self.yaw_deg)
        dx, dy = x - self.centre_x, y - self.centre_y
        local_x = dx * cos(angle) - dy * sin(angle)
        local_y = dx * sin(angle) + dy * cos(angle)
        return abs(local_x) <= self.half_width and abs(local_y) <= self.half_height


@dataclass
class CoverageCell:
    lat: float
    lon: float
    count: int
    #: Grid indices, used to find neighbours.
    gx: int = 0
    gy: int = 0
    #: True when every surrounding cell was also photographed. A thin patch in
    #: the middle of good coverage is a real hole; a thin patch on the perimeter
    #: is just the edge of the survey, which is always thin.
    interior: bool = False


@dataclass
class CoverageReport:
    photos: int
    cells: list[CoverageCell] = field(default_factory=list)
    cell_size_m: float = 10.0
    min_required: int = MIN_PHOTOS_FOR_RECONSTRUCTION

    @property
    def covered_cells(self) -> list[CoverageCell]:
        return [c for c in self.cells if c.count >= self.min_required]

    @property
    def seen_cells(self) -> list[CoverageCell]:
        return [c for c in self.cells if c.count > 0]

    @property
    def thin_cells(self) -> list[CoverageCell]:
        """Photographed too few times to reconstruct — including not at all."""
        return [c for c in self.cells if c.count < self.min_required]

    @property
    def gap_cells(self) -> list[CoverageCell]:
        """Under-covered ground surrounded by good coverage — worth re-flying.

        Includes cells photographed **zero** times, which are the worst case: an
        earlier version recorded only cells at least one photo saw, so a complete
        hole was silently absent from the report rather than flagged.

        The perimeter of every survey is thin, because the outermost photos have
        neighbours on one side only, so only interior cells count. Reporting the
        edge would cry wolf on every flight.
        """
        return [c for c in self.thin_cells if c.interior]

    @property
    def edge_cells(self) -> list[CoverageCell]:
        return [c for c in self.cells if 0 < c.count < self.min_required and not c.interior]

    @property
    def coverage_fraction(self) -> float:
        seen = self.seen_cells
        if not seen:
            return 0.0
        return len(self.covered_cells) / len(seen)

    @property
    def is_complete(self) -> bool:
        return not self.gap_cells

    def summary(self) -> str:
        if not self.photos:
            return "No geotagged photos to analyse"

        edge_note = (
            f" The {len(self.edge_cells)} thin cells around the perimeter are "
            "normal — the outermost photos have neighbours on one side only."
            if self.edge_cells
            else ""
        )

        if self.is_complete:
            return (
                f"{self.photos} photos, no interior gaps: everywhere inside the "
                f"flown area is covered by at least {self.min_required} photos."
                + edge_note
            )

        area = len(self.gap_cells) * self.cell_size_m**2
        missed = sum(1 for c in self.gap_cells if c.count == 0)
        never = f", {missed} of them never photographed at all" if missed else ""
        return (
            f"{self.photos} photos, {len(self.gap_cells)} interior gap(s) covering "
            f"about {area:,.0f} m2{never} — surrounded by good coverage, so "
            f"something was missed. Worth re-flying before you leave." + edge_note
        )


def footprints_from_manifest(
    manifest_path: str | Path, camera: Camera, frame: LocalFrame | None = None
) -> tuple[list[PhotoFootprint], LocalFrame]:
    """Build footprints from a capture manifest written during the flight."""
    everything, _ = read_records(Path(manifest_path))
    # A trigger that failed to produce a file covers no ground.
    return _record_footprints([r for r in everything if r.get("file")], camera, frame)


def _record_footprints(
    records: list[dict], camera: Camera, frame: LocalFrame | None
) -> tuple[list[PhotoFootprint], LocalFrame]:
    records = [r for r in records if r.get("lat") is not None and r.get("lon") is not None]
    positions: list[LatLon] = [(r["lat"], r["lon"]) for r in records]
    if not positions:
        return [], frame or LocalFrame(0.0, 0.0)

    frame = frame or LocalFrame.centred_on(positions)

    footprints = []
    for record in records:
        altitude = record.get("alt_rel_m")
        if not altitude or altitude <= 0:
            continue  # without height above ground the footprint is unknowable
        across, along = camera.footprint_m(altitude)
        x, y = frame.to_local((record["lat"], record["lon"]))
        footprints.append(
            PhotoFootprint(x, y, across / 2, along / 2, record.get("yaw_deg") or 0.0)
        )

    return footprints, frame


def footprints_from_photos(
    photo_paths: list[str | Path],
    camera: Camera,
    ground_altitude_m: float | None = None,
    frame: LocalFrame | None = None,
) -> tuple[list[PhotoFootprint], LocalFrame]:
    """Build footprints from geotagged photos.

    EXIF records altitude above sea level, not above ground, so the terrain
    height must be supplied or inferred. Without it, footprint size would be
    wrong by whatever the site sits above sea level — which for most places is
    a great deal.
    """
    from .companion.geotag import read_geotag

    tags = [(p, read_geotag(p)) for p in photo_paths]
    located = [(p, t) for p, t in tags if t is not None]
    if not located:
        return [], frame or LocalFrame(0.0, 0.0)

    frame = frame or LocalFrame.centred_on([(t.lat, t.lon) for _, t in located])

    if ground_altitude_m is None:
        # Assume the lowest recorded altitude is roughly ground level. Crude,
        # but far better than treating sea level as the ground.
        ground_altitude_m = min(t.altitude_m for _, t in located)

    footprints = []
    for _, tag in located:
        height = tag.altitude_m - ground_altitude_m
        if height <= 0:
            continue
        across, along = camera.footprint_m(height)
        x, y = frame.to_local((tag.lat, tag.lon))
        footprints.append(
            PhotoFootprint(x, y, across / 2, along / 2, tag.yaw_deg or 0.0)
        )

    return footprints, frame


def analyse_coverage(
    footprints: list[PhotoFootprint],
    frame: LocalFrame,
    cell_size_m: float = 10.0,
    min_required: int = MIN_PHOTOS_FOR_RECONSTRUCTION,
    margin_m: float = 20.0,
) -> CoverageReport:
    """Count how many photos see each patch of ground."""
    report = CoverageReport(
        photos=len(footprints), cell_size_m=cell_size_m, min_required=min_required
    )
    if not footprints:
        return report

    xs = [f.centre_x for f in footprints]
    ys = [f.centre_y for f in footprints]
    reach = max(max(f.half_width, f.half_height) for f in footprints) + margin_m

    x0, x1 = min(xs) - reach, max(xs) + reach
    y0, y1 = min(ys) - reach, max(ys) + reach

    # Bucket footprints by cell so each grid point only tests nearby photos.
    # Without this a 2000-photo survey is an hour of brute force.
    buckets: dict[tuple[int, int], list[PhotoFootprint]] = {}
    for footprint in footprints:
        span = max(footprint.half_width, footprint.half_height)
        for gx in range(
            int((footprint.centre_x - span - x0) // cell_size_m),
            int((footprint.centre_x + span - x0) // cell_size_m) + 1,
        ):
            for gy in range(
                int((footprint.centre_y - span - y0) // cell_size_m),
                int((footprint.centre_y + span - y0) // cell_size_m) + 1,
            ):
                buckets.setdefault((gx, gy), []).append(footprint)

    columns = int((x1 - x0) / cell_size_m) + 1
    rows = int((y1 - y0) / cell_size_m) + 1

    for gx in range(columns):
        x = x0 + (gx + 0.5) * cell_size_m
        for gy in range(rows):
            y = y0 + (gy + 0.5) * cell_size_m
            candidates = buckets.get((gx, gy)) or []
            count = sum(1 for f in candidates if f.contains(x, y))
            # Every cell is recorded, including zero-count ones. Ground nobody
            # photographed is the most important thing this can find, and
            # omitting it makes a complete hole invisible.
            lat, lon = frame.to_latlon((x, y))
            report.cells.append(
                CoverageCell(lat=lat, lon=lon, count=count, gx=gx, gy=gy)
            )

    _mark_interior(report)
    return report


def _mark_interior(report: CoverageReport) -> None:
    """Flag cells whose eight neighbours are all *well covered*.

    Distinguishes a genuine hole from the naturally thin perimeter. Requiring
    neighbours to be merely photographed is not enough: the second ring in from
    the edge is surrounded by thin cells that are themselves photographed, so it
    would be reported as an interior hole on every flight.

    A real gap is a thin patch with good coverage on every side — the signature
    of a dropped trigger or a gust pushing the aircraft off line, rather than the
    edge of the survey.
    """
    well_covered = {
        (c.gx, c.gy) for c in report.cells if c.count >= report.min_required
    }
    for cell in report.cells:
        cell.interior = all(
            (cell.gx + dx, cell.gy + dy) in well_covered
            for dx in (-1, 0, 1)
            for dy in (-1, 0, 1)
            if (dx, dy) != (0, 0)
        )


# -- did the whole flight work? ---------------------------------------------


@dataclass
class FlightCheck:
    """The verdict on one flight, however many folders it was saved in."""

    folders: list[Path]
    triggers: int
    photos: int
    #: Share of the survey area seen by enough photos, 0 to 1.
    area_fraction: float
    survey_area_m2: float
    #: Whether the area comes from the uploaded plan or only from the triggers.
    from_plan: bool
    report: CoverageReport
    thin_spots: list[CoverageCell] = field(default_factory=list)
    #: Patches of thin ground with well covered ground all round, of any size.
    holes: list[list[CoverageCell]] = field(default_factory=list)
    #: Reasons the survey area itself is not known, so a pass would mean nothing.
    unknowns: list[str] = field(default_factory=list)
    unreadable_lines: int = 0
    #: Photos in the log whose file is not in the folder.
    absent_files: int = 0
    warnings: list[str] = field(default_factory=list)

    @property
    def missed(self) -> int:
        return self.triggers - self.photos

    @property
    def problems(self) -> list[str]:
        found = []
        if self.area_fraction < MIN_AREA_FRACTION:
            found.append(
                f"only {_percent(self.area_fraction)} of the survey area was seen by at "
                f"least {self.report.min_required} photos; {MIN_AREA_FRACTION:.0%} is needed"
            )
        if self.triggers and self.missed / self.triggers > MAX_MISSED_FRACTION:
            found.append(
                f"{_percent(self.missed / self.triggers)} of triggers produced no photo; "
                f"the limit is {MAX_MISSED_FRACTION:.0%}"
            )
        cell_m2 = self.report.cell_size_m ** 2
        unseen = sum(1 for c in self.thin_spots if c.count == 0) * cell_m2
        if unseen > MAX_UNSEEN_M2:
            found.append(f"{unseen:,.0f} m2 of the survey area has no photo at all")
        if self.holes:
            area = sum(len(h) for h in self.holes) * cell_m2
            found.append(f"{len(self.holes)} hole(s) inside the covered area, {area:,.0f} m2")
        return found

    @property
    def verdict(self) -> str:
        if self.problems:
            return "FAIL"
        return "CANNOT CONFIRM" if self.unknowns else "PASS"

    @property
    def passed(self) -> bool:
        return self.verdict == "PASS"


def _percent(fraction: float) -> str:
    """One decimal, so 89.7% is never shown as a failing 90%."""
    return f"{fraction * 100:.1f}%"


def check_flight(
    folders: list[str | Path],
    camera: Camera,
    cell_size_m: float = 10.0,
    min_required: int = MIN_PHOTOS_FOR_RECONSTRUCTION,
) -> FlightCheck:
    """Judge a flight from its photo logs. Several folders are taken as one flight.

    The survey area comes from the uploaded plan when it was saved with the
    photos. Without one it is the area spanned by every trigger, including those
    that produced no photo, so a flight that ended early cannot be noticed.
    """
    folders = list(dict.fromkeys(Path(f).resolve() for f in folders))
    records, unreadable, absent, plan, flights = [], 0, 0, None, set()
    for folder in folders:
        rows, bad = read_records(folder / "captures.jsonl")
        unreadable += bad
        flights |= {r["flight"] for r in rows if r.get("flight")}
        images = folder / "images"
        for row in rows:
            if row.get("file") and not _has_photo(images / row["file"]):
                absent += 1
                row = {**row, "file": None}
            records.append(row)
        plan = plan or _load_plan(folder)

    taken = [r for r in records if r.get("file")]
    located = [r for r in records if r.get("lat") is not None and r.get("lon") is not None]
    corners = plan["waypoints"] if plan else [(r["lat"], r["lon"]) for r in located]
    frame = LocalFrame.centred_on([tuple(c) for c in corners]) if corners else None

    photos, frame = _record_footprints(taken, camera, frame)
    triggered, _ = _record_footprints(located, camera, frame)
    expected = triggered
    unknowns = []
    if plan:
        planned = _planned_footprints(plan, camera, frame)
        off_plan = _share_away_from(planned, triggered)
        if off_plan > MAX_OFF_PLAN_FRACTION:
            unknowns.append(
                f"{off_plan:.0%} of triggers were away from the saved plan, so it is "
                "probably for another survey and was not used"
            )
            plan = None
        else:
            expected = planned
    if plan is None and len(located) < len(records):
        unknowns.append(
            f"there is no usable plan, and {len(records) - len(located)} missed trigger(s) "
            "have no known position, so some of the survey area may be left out"
        )
    report = analyse_coverage(photos, frame, cell_size_m, min_required)
    fraction, area, thin, holes = _score_area(
        expected, photos, frame, cell_size_m, min_required
    )

    warnings = []
    if len(flights) > 1:
        warnings.append(f"these folders are from {len(flights)} different flights")
    if len(photos) < len(taken):
        warnings.append(f"{len(taken) - len(photos)} photo(s) have no usable position or height")
    return FlightCheck(
        folders=folders, triggers=len(records), photos=len(taken),
        area_fraction=fraction, survey_area_m2=area, from_plan=plan is not None,
        report=report, thin_spots=thin, holes=holes, unknowns=unknowns, unreadable_lines=unreadable,
        absent_files=absent, warnings=warnings,
    )


def missing_parts(folders: list[Path]) -> list[str]:
    """Folders beside these that belong to the same flight but were left out."""
    given = {f.resolve() for f in folders}
    flights = {_flight_name(f) for f in given} - {None}
    beside = {d for f in given for d in f.parent.iterdir() if d.is_dir()} - given
    return sorted(d.name for d in beside if _flight_name(d) in flights)


def _flight_name(folder: Path) -> str | None:
    try:
        records, _ = read_records(folder / "captures.jsonl")
    except OSError:
        return None
    return next((r["flight"] for r in records if r.get("flight")), None)


def _has_photo(path: Path) -> bool:
    try:
        return path.stat().st_size > 0
    except OSError:
        return False


def _load_plan(folder: Path) -> dict | None:
    try:
        plan = json.loads((folder / "plan.json").read_text(encoding="utf-8"))
        usable = (
            len(plan["waypoints"]) >= 2
            and plan["altitude_m"] > 0
            and plan["trigger_distance_m"] > 0
        )
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return plan if usable else None


def _planned_footprints(plan: dict, camera: Camera, frame: LocalFrame) -> list[PhotoFootprint]:
    """Where the photos would fall if the plan were flown perfectly."""
    across, along = camera.footprint_m(plan["altitude_m"])
    points = [frame.to_local(tuple(w)) for w in plan["waypoints"]]
    footprints = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        length = hypot(x1 - x0, y1 - y0)
        yaw = degrees(atan2(x1 - x0, y1 - y0))
        steps = max(1, round(length / plan["trigger_distance_m"]))
        for n in range(steps + 1):
            t = n / steps
            footprints.append(PhotoFootprint(
                x0 + t * (x1 - x0), y0 + t * (y1 - y0), across / 2, along / 2, yaw
            ))
    return footprints


def _share_away_from(
    planned: list[PhotoFootprint], triggered: list[PhotoFootprint]
) -> float:
    """Share of triggers more than about a footprint from any planned photo."""
    if not triggered:
        return 0.0
    reach = 2 * max(planned[0].half_width, planned[0].half_height)
    near = _photo_index(
        [replace(p, half_width=reach, half_height=reach) for p in planned], reach
    )
    return sum(1 for t in triggered if not near(t.centre_x, t.centre_y)) / len(triggered)


def _score_area(
    expected: list[PhotoFootprint],
    photos: list[PhotoFootprint],
    frame: LocalFrame,
    cell_size_m: float,
    min_required: int,
) -> tuple[float, float, list[CoverageCell], list[list[CoverageCell]]]:
    """Share of the survey area seen by enough photos, its size, thin spots and holes.

    The area is the ground with expected photos close by on every side. Ground
    beyond the outermost photos is only ever seen from one side, so it is not
    counted, and neither is the notch in an L-shaped survey.
    """
    if not expected:
        return 0.0, 0.0, [], []
    # "Close by" reaches past the footprints themselves. Otherwise photos too far
    # apart to overlap would leave the ground between them out of the score.
    around = _photo_index([
        replace(f, half_width=f.half_width * NEARBY, half_height=f.half_height * NEARBY)
        for f in expected
    ], cell_size_m)
    did_see = _photo_index(photos, cell_size_m)

    xs, ys = [f.centre_x for f in expected], [f.centre_y for f in expected]
    area, enough, thin = set(), 0, []
    for gx in range(int((max(xs) - min(xs)) / cell_size_m) + 1):
        for gy in range(int((max(ys) - min(ys)) / cell_size_m) + 1):
            x = min(xs) + (gx + 0.5) * cell_size_m
            y = min(ys) + (gy + 0.5) * cell_size_m
            outline = _convex_hull([(f.centre_x, f.centre_y) for f in around(x, y)])
            if len(outline) < 3 or not _inside(outline, x, y):
                continue
            area.add((gx, gy))
            count = len(did_see(x, y))
            if count >= min_required:
                enough += 1
            else:
                lat, lon = frame.to_latlon((x, y))
                thin.append(CoverageCell(lat=lat, lon=lon, count=count, gx=gx, gy=gy))
    fraction = enough / len(area) if area else 0.0
    return fraction, len(area) * cell_size_m**2, thin, _find_holes(thin, area)


def _find_holes(
    thin: list[CoverageCell], area: set[tuple[int, int]]
) -> list[list[CoverageCell]]:
    """Connected patches of thin cells that do not reach the edge of the area.

    The edge of any survey is thin, so a patch touching it is left to the other
    tests: the share of the area covered, and ground with no photo at all.
    """
    left = {(c.gx, c.gy): c for c in thin}
    holes = []
    while left:
        waiting = [left.popitem()[1]]
        patch, at_edge = [], False
        while waiting:
            cell = waiting.pop()
            patch.append(cell)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    beside = (cell.gx + dx, cell.gy + dy)
                    at_edge = at_edge or beside not in area
                    if beside in left:
                        waiting.append(left.pop(beside))
        if not at_edge:
            holes.append(patch)
    return holes


def _photo_index(footprints: list[PhotoFootprint], cell_size_m: float):
    """A function giving the footprints that contain a point."""
    buckets: dict[tuple[int, int], list[PhotoFootprint]] = {}
    for f in footprints:
        reach = hypot(f.half_width, f.half_height)
        for bx in range(int((f.centre_x - reach) // cell_size_m),
                        int((f.centre_x + reach) // cell_size_m) + 1):
            for by in range(int((f.centre_y - reach) // cell_size_m),
                            int((f.centre_y + reach) // cell_size_m) + 1):
                buckets.setdefault((bx, by), []).append(f)

    def seen_by(x: float, y: float) -> list[PhotoFootprint]:
        nearby = buckets.get((int(x // cell_size_m), int(y // cell_size_m)), ())
        return [f for f in nearby if f.contains(x, y)]

    return seen_by


def _convex_hull(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Corners of the smallest convex shape round the points, anticlockwise."""
    points = sorted(set(points))

    def half(ordered):
        chain: list[tuple[float, float]] = []
        for p in ordered:
            while len(chain) > 1 and _turn(chain[-2], chain[-1], p) <= 0:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    return half(points) + half(points[::-1])


def _turn(a, b, c) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _inside(outline: list[tuple[float, float]], x: float, y: float) -> bool:
    return all(_turn(a, b, (x, y)) >= 0 for a, b in zip(outline, outline[1:] + outline[:1]))
