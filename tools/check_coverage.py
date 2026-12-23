"""Check that a flight photographed its survey area well enough to reconstruct.

    python tools/check_coverage.py C:\\DroneData\\flights\\2026-08-05_071804
    python tools/check_coverage.py <folder> <folder>_part2
    python tools/check_coverage.py <folder> --cell 5 --min-photos 4

Give every folder of a flight that was split by a restart; they are judged
together. Exits with 0 only for PASS, so run it before leaving the site.

Works from the photo log (captures.jsonl). Without one it falls back to the
photos' own geotags, which can only show holes, not how many photos were missed.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import _path  # noqa: F401

from gcs.coverage import (
    FlightCheck,
    analyse_coverage,
    check_flight,
    footprints_from_photos,
    missing_parts,
)
from gcs.planning import CAMERAS
from gcs.planning import PI_CAMERA_MODULE_3 as DEFAULT_CAMERA


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("flight", nargs="+",
                        help="flight folder; several if one flight was split")
    parser.add_argument("--cell", type=float, default=10.0, help="grid size in metres")
    parser.add_argument("--min-photos", type=int, default=3,
                        help="photos needed to reconstruct a point")
    parser.add_argument("--camera", choices=sorted(CAMERAS), help="camera used")
    parser.add_argument("--ground-altitude", type=float,
                        help="site elevation above sea level, when using EXIF")
    args = parser.parse_args()

    camera = CAMERAS.get(args.camera or "", DEFAULT_CAMERA)
    folders = [Path(f) for f in args.flight]
    without_log = [f for f in folders if not (f / "captures.jsonl").is_file()]

    if not without_log:
        check = check_flight(folders, camera, args.cell, args.min_photos)
        show(check, args.cell)
        raise SystemExit(0 if check.passed else 1)
    if len(folders) > 1:
        raise SystemExit(f"No photo log in {without_log[0]}, so the folders cannot be combined.")

    folder = folders[0]
    images = folder / "images" if (folder / "images").is_dir() else folder
    photos = sorted(
        p for p in images.iterdir() if p.suffix.lower() in {".jpg", ".jpeg"}
    ) if images.is_dir() else []
    if not photos:
        raise SystemExit(f"No photo log and no photos found in {folder}")
    print(f"NO PHOTO LOG: using the geotags of {len(photos)} photos. "
          "Missed triggers cannot be counted, only holes.")
    footprints, frame = footprints_from_photos(
        photos, camera, ground_altitude_m=args.ground_altitude
    )

    if not footprints:
        raise SystemExit(
            "No usable photo positions. Without height above ground the ground "
            "footprint cannot be computed."
        )

    report = analyse_coverage(
        footprints, frame, cell_size_m=args.cell, min_required=args.min_photos
    )

    print(f"\n{report.summary()}\n")

    counts = [c.count for c in report.cells if c.count > 0]
    if counts:
        print(f"Photos per point: {min(counts)} worst, "
              f"{sorted(counts)[len(counts) // 2]} median, {max(counts)} best")
        print(f"Reconstructable area: {len(report.covered_cells) * args.cell ** 2:,.0f} m2")

    if report.gap_cells:
        print(f"\nInterior gaps ({len(report.gap_cells)} cells, "
              f"{args.cell:g} m grid) — worst first:")
        for cell in sorted(report.gap_cells, key=lambda c: c.count)[:15]:
            print(f"  {cell.count} photo(s)  {cell.lat:.6f}, {cell.lon:.6f}")
        if len(report.gap_cells) > 15:
            print(f"  ... and {len(report.gap_cells) - 15} more")
        raise SystemExit(1)


def show(check: FlightCheck, cell_size_m: float) -> None:
    if len(check.folders) > 1:
        print(f"One flight in {len(check.folders)} folders: "
              + ", ".join(f.name for f in check.folders))
    source = "the uploaded plan" if check.from_plan else (
        "the triggers; no plan was saved, so a flight that ended early would not show")
    print(f"Survey area: {check.survey_area_m2:,.0f} m2, from {source}")
    print(f"\n{check.verdict}: {check.area_fraction * 100:.1f}% of the "
          f"survey area seen by at least {check.report.min_required} photos")
    print(f"{check.missed} of {check.triggers} triggers produced no photo")
    for problem in check.problems + check.unknowns:
        print(f"  - {problem}")

    if check.absent_files:
        print(f"{check.absent_files} photo(s) in the log are not in the folder: "
              "was the download finished?")
    if check.unreadable_lines:
        print(f"{check.unreadable_lines} line(s) of the photo log were unreadable and skipped")
    for warning in check.warnings:
        print(f"WARNING: {warning}")
    for name in missing_parts(check.folders):
        print(f"WARNING: {name} is part of the same flight. Add it to this command.")

    if check.thin_spots:
        print(f"\nThin spots, worst first ({cell_size_m:g} m grid):")
        for cell in sorted(check.thin_spots, key=lambda c: c.count)[:15]:
            print(f"  {cell.count} photo(s)  {cell.lat:.6f}, {cell.lon:.6f}")
        if len(check.thin_spots) > 15:
            print(f"  ... and {len(check.thin_spots) - 15} more")


if __name__ == "__main__":
    main()
