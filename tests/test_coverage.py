"""Coverage-gap detection tests.

The value of this analysis is entirely in its false-positive and false-negative
behaviour: it must find a real hole, and must not cry wolf over the naturally
thin edge of every survey. Both are tested directly.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

from gcs.coverage import (
    PhotoFootprint,
    _planned_footprints,
    analyse_coverage,
    check_flight,
    footprints_from_manifest,
    missing_parts,
)
from gcs.planning import PI_CAMERA_MODULE_3 as CAM
from gcs.planning import SurveyParams, plan_survey
from gcs.planning.geo import LocalFrame

FRAME = LocalFrame(47.6062, -122.3321)
ROOT = Path(__file__).resolve().parent.parent


def grid_of_photos(spacing=20.0, extent=200.0, skip=None):
    """A lawnmower-like blanket of overlapping footprints.

    ``skip`` is a callable taking (x, y) and returning True where a photo is
    missing, used to punch holes.
    """
    footprints = []
    steps = int(extent / spacing) + 1
    for i in range(steps):
        for j in range(steps):
            x, y = i * spacing, j * spacing
            if skip and skip(x, y):
                continue
            # Generous footprints so a regular grid genuinely overlaps.
            footprints.append(PhotoFootprint(x, y, 35.0, 35.0, 0.0))
    return footprints


class TestFootprint:
    def test_point_inside_is_contained(self):
        assert PhotoFootprint(0, 0, 10, 5, 0).contains(5, 2)

    def test_point_outside_is_not(self):
        assert not PhotoFootprint(0, 0, 10, 5, 0).contains(20, 0)

    def test_rotation_is_respected(self):
        """A point beyond the long axis falls outside once the photo is turned."""
        upright = PhotoFootprint(0, 0, 20, 5, 0)
        turned = PhotoFootprint(0, 0, 20, 5, 90)
        assert upright.contains(15, 0)
        assert not turned.contains(15, 0)
        assert turned.contains(0, 15)


class TestCleanSurvey:
    def test_dense_overlapping_coverage_has_no_gaps(self):
        report = analyse_coverage(grid_of_photos(), FRAME, cell_size_m=10.0)
        assert report.is_complete
        assert report.gap_cells == []

    def test_the_thin_perimeter_is_not_called_a_gap(self):
        """Every survey has a thin edge. Reporting it would cry wolf each flight."""
        report = analyse_coverage(grid_of_photos(), FRAME, cell_size_m=10.0)
        assert report.edge_cells, "expected a naturally thin perimeter"
        assert not report.gap_cells

    def test_summary_explains_the_perimeter(self):
        report = analyse_coverage(grid_of_photos(), FRAME, cell_size_m=10.0)
        assert "no interior gaps" in report.summary()
        assert "perimeter" in report.summary()


class TestHoleDetection:
    def test_a_hole_in_the_middle_is_found(self):
        """The whole point: a dropped strip surrounded by good coverage."""
        hole = lambda x, y: 80 <= x <= 120 and 80 <= y <= 120  # noqa: E731
        report = analyse_coverage(
            grid_of_photos(skip=hole), FRAME, cell_size_m=10.0
        )
        assert not report.is_complete
        assert report.gap_cells

    def test_the_hole_is_reported_in_roughly_the_right_place(self):
        hole = lambda x, y: 80 <= x <= 120 and 80 <= y <= 120  # noqa: E731
        report = analyse_coverage(grid_of_photos(skip=hole), FRAME, cell_size_m=10.0)

        centre_lat, centre_lon = FRAME.to_latlon((100.0, 100.0))
        nearest = min(
            report.gap_cells,
            key=lambda c: abs(c.lat - centre_lat) + abs(c.lon - centre_lon),
        )
        assert abs(nearest.lat - centre_lat) < 0.001
        assert abs(nearest.lon - centre_lon) < 0.001

    def test_summary_calls_for_a_re_fly(self):
        hole = lambda x, y: 80 <= x <= 120 and 80 <= y <= 120  # noqa: E731
        report = analyse_coverage(grid_of_photos(skip=hole), FRAME, cell_size_m=10.0)
        assert "re-flying" in report.summary()

    def test_a_stricter_requirement_finds_more_thin_ground(self):
        sparse = grid_of_photos(spacing=45.0)
        lenient = analyse_coverage(sparse, FRAME, cell_size_m=10.0, min_required=2)
        strict = analyse_coverage(sparse, FRAME, cell_size_m=10.0, min_required=6)
        assert len(strict.thin_cells) > len(lenient.thin_cells)


class TestEmptyInput:
    def test_no_photos_reports_plainly(self):
        report = analyse_coverage([], FRAME)
        assert report.photos == 0
        assert "No geotagged photos" in report.summary()
        assert report.coverage_fraction == 0.0


class TestManifest:
    def write(self, tmp_path, records):
        path = tmp_path / "captures.jsonl"
        path.write_text("\n".join(json.dumps(r) for r in records), encoding="utf-8")
        return path

    def test_reads_positions_and_altitude(self, tmp_path):
        records = [
            {"seq": i, "file": f"IMG_{i:04d}.jpg", "lat": 47.6 + i * 1e-4,
             "lon": -122.3, "alt_rel_m": 80.0, "yaw_deg": 0.0}
            for i in range(5)
        ]
        footprints, _ = footprints_from_manifest(self.write(tmp_path, records), CAM)
        assert len(footprints) == 5

    def test_failed_captures_cover_no_ground(self, tmp_path):
        """A trigger that produced no file photographed nothing."""
        records = [
            {"seq": 1, "file": "IMG_0001.jpg", "lat": 47.6, "lon": -122.3,
             "alt_rel_m": 80.0, "yaw_deg": 0.0},
            {"seq": 2, "file": None, "error": "camera failure", "lat": 47.6001,
             "lon": -122.3, "alt_rel_m": 80.0, "yaw_deg": 0.0},
        ]
        footprints, _ = footprints_from_manifest(self.write(tmp_path, records), CAM)
        assert len(footprints) == 1

    def test_photos_without_height_are_skipped(self, tmp_path):
        """Footprint size is unknowable without height above ground."""
        records = [
            {"seq": 1, "file": "a.jpg", "lat": 47.6, "lon": -122.3, "alt_rel_m": None},
            {"seq": 2, "file": "b.jpg", "lat": 47.6, "lon": -122.3, "alt_rel_m": 0.0},
        ]
        footprints, _ = footprints_from_manifest(self.write(tmp_path, records), CAM)
        assert footprints == []

    def test_higher_flight_covers_more_ground_per_photo(self, tmp_path):
        low = [{"seq": 1, "file": "a.jpg", "lat": 47.6, "lon": -122.3, "alt_rel_m": 40.0}]
        high = [{"seq": 1, "file": "a.jpg", "lat": 47.6, "lon": -122.3, "alt_rel_m": 120.0}]
        low_fp, _ = footprints_from_manifest(self.write(tmp_path, low), CAM)
        high_fp, _ = footprints_from_manifest(
            self.write(tmp_path / "sub", high) if (tmp_path / "sub").mkdir() or True else None,
            CAM,
        )
        assert high_fp[0].half_width > low_fp[0].half_width


SQUARE = ((0, 0), (200, 0), (200, 200), (0, 200))
L_SHAPE = ((0, 0), (200, 0), (200, 80), (80, 80), (80, 200), (0, 200))
U_SHAPE = ((0, 0), (200, 0), (200, 200), (140, 200), (140, 60), (60, 60), (60, 200), (0, 200))


def fly(folder, shape=SQUARE, overlap=0.5, keep=lambda i, n: "photo", plan=True, flight="f",
        half=None):
    """Write the folder a survey would leave behind.

    ``keep(i, n)`` says what became of trigger i of n: "photo", "missed", "lost"
    (no position known) or None when it never fired. ``half`` keeps only the first
    or second half, for a flight split into two folders.
    """
    survey = plan_survey(
        [FRAME.to_latlon(c) for c in shape], CAM,
        SurveyParams(altitude_m=40, front_overlap=overlap, side_overlap=overlap,
                     ground_speed_ms=8),
    )
    saved = {"waypoints": [[w.lat, w.lon] for w in survey.waypoints], "altitude_m": 40,
             "trigger_distance_m": survey.photo_spacing_m}
    points = _planned_footprints(saved, CAM, FRAME)
    (folder / "images").mkdir(parents=True)
    rows = []
    for i, p in enumerate(points):
        what = keep(i, len(points))
        if half is not None and (i < len(points) // 2) != (half == 1):
            continue
        if what is None:
            continue
        lat, lon = FRAME.to_latlon((p.centre_x, p.centre_y))
        name = f"IMG_{i:04d}.jpg" if what == "photo" else None
        if name:
            (folder / "images" / name).write_bytes(b"jpeg")
        rows.append({"file": name, "flight": flight, "alt_rel_m": 40, "yaw_deg": p.yaw_deg,
                     "lat": None if what == "lost" else lat,
                     "lon": None if what == "lost" else lon})
    (folder / "captures.jsonl").write_text("\n".join(map(json.dumps, rows)) + "\n")
    if plan:
        (folder / "plan.json").write_text(json.dumps(saved))
    return folder


def every_second(i, n):
    return "photo" if i % 2 == 0 else "missed"


class TestFlightCheck:
    @pytest.mark.parametrize("plan", [True, False])
    @pytest.mark.parametrize("overlap", [0.5, 0.7])
    @pytest.mark.parametrize("shape", [SQUARE, L_SHAPE, U_SHAPE])
    def test_a_complete_flight_passes(self, tmp_path, shape, overlap, plan):
        check = check_flight([fly(tmp_path / "a", shape, overlap, plan=plan)], CAM)
        assert check.passed, check.problems
        assert check.missed == 0

    @pytest.mark.parametrize("plan", [True, False])
    @pytest.mark.parametrize("overlap", [0.5, 0.7])
    def test_losing_every_second_photo_fails(self, tmp_path, overlap, plan):
        """At 70% overlap nearly every point is still seen three times."""
        check = check_flight(
            [fly(tmp_path / "a", overlap=overlap, keep=every_second, plan=plan)], CAM)
        assert not check.passed
        assert check.missed == check.triggers // 2

    def test_losing_every_second_photo_cuts_the_area_at_low_overlap(self, tmp_path):
        check = check_flight([fly(tmp_path / "a", keep=every_second)], CAM)
        assert check.area_fraction < 0.5
        assert any("of the survey area" in p for p in check.problems)

    def test_triggers_with_no_position_count_as_missed(self, tmp_path):
        check = check_flight(
            [fly(tmp_path / "a", keep=lambda i, n: "lost" if 10 <= i < 15 else "photo")], CAM)
        assert check.missed == 5

    def test_a_flight_that_ended_early_fails_against_the_plan(self, tmp_path):
        """Nothing in the log is wrong: the missing half was never triggered."""
        check = check_flight(
            [fly(tmp_path / "a", overlap=0.7, keep=lambda i, n: "photo" if i < n / 2 else None)],
            CAM)
        assert check.missed == 0
        assert not check.passed

    def test_both_folders_of_a_split_flight_are_judged_together(self, tmp_path):
        one = fly(tmp_path / "one", half=1)
        two = fly(tmp_path / "two", half=2)
        assert not check_flight([one], CAM).passed
        check = check_flight([one, two], CAM)
        assert check.passed, check.problems
        assert check.warnings == []
        assert missing_parts([one]) == ["two"]
        assert missing_parts([one, two]) == []

    def test_different_flights_given_together_are_pointed_out(self, tmp_path):
        check = check_flight(
            [fly(tmp_path / "a", flight="a"), fly(tmp_path / "b", flight="b")], CAM)
        assert "different flights" in check.warnings[0]

    def test_a_half_written_last_line_costs_only_itself(self, tmp_path):
        folder = fly(tmp_path / "a")
        with (folder / "captures.jsonl").open("ab") as handle:
            handle.write(b'{"seq": 99, "file": "IMG_\xc3')
        check = check_flight([folder], CAM)
        assert check.unreadable_lines == 1
        assert check.passed

    def test_a_logged_photo_whose_file_is_gone_is_not_counted(self, tmp_path):
        folder = fly(tmp_path / "a")
        for photo in sorted((folder / "images").iterdir())[::2]:
            photo.unlink()
        check = check_flight([folder], CAM)
        assert check.absent_files and not check.passed

    def test_no_photos_at_all_fails(self, tmp_path):
        assert not check_flight([fly(tmp_path / "a", keep=lambda i, n: "missed")], CAM).passed

    @pytest.mark.parametrize("size", [30, 80, 110])
    def test_a_hole_of_any_size_fails(self, tmp_path, size):
        """A wide hole once passed because only one-cell holes were noticed."""
        big = ((0, 0), (300, 0), (300, 300), (0, 300))
        folder = fly(tmp_path / "a", big, 0.7)
        rows = [json.loads(r) for r in (folder / "captures.jsonl").read_text().splitlines()]
        for r in rows:
            x, y = FRAME.to_local((r["lat"], r["lon"]))
            if abs(x - 150) < size / 2 + 10 and abs(y - 150) < size / 2 + 10:
                r["file"] = None
        (folder / "captures.jsonl").write_text("\n".join(map(json.dumps, rows)))
        check = check_flight([folder], CAM)
        assert any("inside the covered area" in p for p in check.problems)

    def test_a_missing_strip_at_the_edge_fails(self, tmp_path):
        """93% of the area is covered, but the rest has no photos at all."""
        big = ((0, 0), (300, 0), (300, 300), (0, 300))
        check = check_flight(
            [fly(tmp_path / "a", big, 0.7, keep=lambda i, n: "photo" if i < n * 0.84 else "lost")],
            CAM)
        assert check.verdict == "FAIL"
        assert any("no photo at all" in p for p in check.problems)

    def test_without_a_plan_unplaced_losses_cannot_be_confirmed(self, tmp_path):
        """The lost end of the survey is simply absent from the area."""
        check = check_flight(
            [fly(tmp_path / "a", overlap=0.7, plan=False,
                 keep=lambda i, n: "photo" if i < n * 0.85 else "lost")], CAM)
        assert check.verdict == "CANNOT CONFIRM" and not check.passed

    def test_a_plan_from_another_survey_is_not_trusted(self, tmp_path):
        """A small old plan must not pass a larger flight that was cut short."""
        folder = fly(tmp_path / "a", ((0, 0), (400, 0), (400, 200), (0, 200)), 0.7)
        small = fly(tmp_path / "old", ((0, 0), (100, 0), (100, 100), (0, 100)), 0.7)
        (folder / "plan.json").write_bytes((small / "plan.json").read_bytes())
        check = check_flight([folder], CAM)
        assert check.verdict == "CANNOT CONFIRM" and not check.from_plan
        assert "another survey" in check.unknowns[0]


def test_coverage_tool_exit_status(tmp_path):
    def run(*folders):
        return subprocess.run(
            [sys.executable, "tools/check_coverage.py", *map(str, folders)],
            cwd=ROOT, capture_output=True, text=True, timeout=60,
        )

    good = run(fly(tmp_path / "good", half=1), fly(tmp_path / "good2", half=2))
    assert good.returncode == 0, good.stdout + good.stderr
    assert "PASS" in good.stdout and "One flight in 2 folders" in good.stdout
    bad = run(fly(tmp_path / "bad", keep=every_second, flight="other"))
    assert bad.returncode == 1 and "FAIL" in bad.stdout
    assert "triggers produced no photo" in bad.stdout
