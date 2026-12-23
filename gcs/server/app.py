"""Local web app: browse reconstructions, view maps and 3D models.

Serves a single-page frontend and a small JSON API over the flight data
directory. Runs on the operator's laptop; nothing here is exposed to a network
beyond localhost by default.

    python -m gcs.server            # then open http://127.0.0.1:8000
"""

from __future__ import annotations

import json as _json
import logging
import os
import re
import statistics
import threading
import time
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from ..planning import (
    CAMERAS,
    DEADCAT_7IN,
    PI_CAMERA_MODULE_3,
    Battery,
    Pattern,
    SurveyParams,
    plan_survey,
)
from ..link.fence import build_fence, build_fence_around_waypoints, contains
from ..offload import CompanionClient, CompanionError
from ..processing.odm import docker_problem, find_products, run_reconstruction, stream_reconstruction, Progress, ReconstructionError

log = logging.getLogger(__name__)

#: Root holding one folder per reconstruction. Override with DRONE_DATA_DIR.
DATA_ROOT = Path(os.environ.get("DRONE_DATA_DIR", r"C:\DroneData\samples"))

STATIC_DIR = Path(__file__).parent / "static"

app = FastAPI(title="drone-gcs", docs_url=None, redoc_url=None)


def _safe_path(project: str, relative: str) -> Path:
    """Resolve a path inside a project, refusing anything that escapes it.

    Serving arbitrary user-supplied paths from disk is how a local viewer turns
    into a file-disclosure bug, so every request is resolved and checked to be
    within the project directory.
    """
    project_dir = (DATA_ROOT / project).resolve()
    if not str(project_dir).startswith(str(DATA_ROOT.resolve())):
        raise HTTPException(400, "invalid project")

    target = (project_dir / relative).resolve()
    if not str(target).startswith(str(project_dir)):
        raise HTTPException(400, "path escapes project directory")
    if not target.is_file():
        raise HTTPException(404, f"not found: {relative}")
    return target


def _describe(project_dir: Path) -> dict:
    products = find_products(project_dir)
    images_dir = project_dir / "images"
    photo_count = (
        len([p for p in images_dir.iterdir() if p.suffix.lower() in {".jpg", ".jpeg"}])
        if images_dir.is_dir()
        else 0
    )

    def relative(path: Path | None) -> str | None:
        return str(path.relative_to(project_dir)).replace("\\", "/") if path else None

    return {
        "name": project_dir.name,
        "photos": photo_count,
        "has_map": products.has_map,
        "has_3d_model": products.has_3d_model,
        # Downloadable data products.
        "products": {
            "orthophoto": relative(products.orthophoto),
            "textured_model": relative(products.textured_model),
            "point_cloud": relative(products.point_cloud),
            "dsm": relative(products.dsm),
            "report": relative(products.report),
        },
        # Rendered map layers, kept separate from products so the download list
        # stays data rather than pictures of data.
        "layers": {
            "ortho": relative(products.orthophoto_preview),
            "elevation": relative(products.dsm_preview),
            "elevation_legend": relative(products.dsm_legend),
            "overlap": relative(products.overlap_preview),
            "overlap_legend": relative(products.overlap_legend),
            "cameras": relative(products.camera_positions_preview),
        },
    }


@app.get("/api/projects")
def list_projects() -> list[dict]:
    """Every reconstruction found under the data root, newest first."""
    if not DATA_ROOT.is_dir():
        return []
    projects = [
        d for d in DATA_ROOT.iterdir()
        if d.is_dir() and ((d / "images").is_dir() or (d / "odm_orthophoto").is_dir())
    ]
    projects.sort(key=lambda d: d.stat().st_mtime, reverse=True)
    return [_describe(d) for d in projects]


@app.get("/api/projects/{project}")
def get_project(project: str) -> dict:
    project_dir = (DATA_ROOT / project).resolve()
    if not project_dir.is_dir():
        raise HTTPException(404, "no such project")
    return _describe(project_dir)


@app.get("/api/projects/{project}/stats")
def get_stats(project: str) -> dict:
    """Survey statistics read from the photos' own geotags."""
    from ..companion.geotag import read_geotag
    from ..planning.geo import haversine_m

    images_dir = (DATA_ROOT / project).resolve() / "images"
    if not images_dir.is_dir():
        raise HTTPException(404, "no images folder")

    photos = sorted(
        p for p in images_dir.iterdir() if p.suffix.lower() in {".jpg", ".jpeg"}
    )
    tags = [t for t in (read_geotag(p) for p in photos) if t is not None]
    if not tags:
        return {"photos": len(photos), "geotagged": 0}

    lats = [t.lat for t in tags]
    lons = [t.lon for t in tags]
    alts = [t.altitude_m for t in tags]
    steps = [
        haversine_m((a.lat, a.lon), (b.lat, b.lon)) for a, b in zip(tags, tags[1:])
    ]

    return {
        "photos": len(photos),
        "geotagged": len(tags),
        "with_heading": sum(1 for t in tags if t.yaw_deg is not None),
        "centre": {"lat": sum(lats) / len(lats), "lon": sum(lons) / len(lons)},
        "bounds": {
            "north": max(lats), "south": min(lats),
            "east": max(lons), "west": min(lons),
        },
        "altitude": {
            "min": min(alts), "max": max(alts), "mean": sum(alts) / len(alts)
        },
        "extent_m": {
            "width": haversine_m(
                (sum(lats) / len(lats), min(lons)), (sum(lats) / len(lats), max(lons))
            ),
            "height": haversine_m(
                (min(lats), sum(lons) / len(lons)), (max(lats), sum(lons) / len(lons))
            ),
        },
        "spacing_m": {
            # statistics.median, not the upper-middle element, so this agrees
            # with tools/inspect_photos.py on the same data.
            "median": statistics.median(steps) if steps else None,
            "min": min(steps) if steps else None,
            "max": max(steps) if steps else None,
        },
        "camera_positions": [
            {"lat": t.lat, "lon": t.lon, "yaw": t.yaw_deg} for t in tags
        ],
    }


@app.get("/api/projects/{project}/shots")
def get_shots(project: str) -> list:
    """Camera positions from the reconstruction, sorted by capture time."""
    project_dir = (DATA_ROOT / project).resolve()
    if not str(project_dir).startswith(str(DATA_ROOT.resolve())):
        raise HTTPException(400, "invalid project")
    geojson_path = project_dir / "odm_report" / "shots.geojson"
    if not geojson_path.is_file():
        return []
    data = _json.loads(geojson_path.read_text())
    features = data.get("features", [])
    features.sort(key=lambda f: f.get("properties", {}).get("capture_time", 0))
    return features


# -- mission planning ------------------------------------------------------


class PlanRequest(BaseModel):
    """A survey area plus the parameters that turn it into a flight."""

    #: Polygon vertices as [latitude, longitude] pairs, unclosed.
    polygon: list[tuple[float, float]] = Field(min_length=3)
    altitude_m: float = Field(gt=0, le=500)
    front_overlap: float = Field(default=0.70, ge=0, lt=1)
    side_overlap: float = Field(default=0.70, ge=0, lt=1)
    ground_speed_ms: float = Field(default=8.0, gt=0, le=30)
    heading_deg: float = 0.0
    auto_heading: bool = False
    pattern: str = "nadir"
    camera: str | None = None
    #: Hold the entire flight inside the drawn boundary, turn overshoot included.
    #: On by default: a drawn boundary usually means real obstacles.
    keep_inside: bool = True

    #: Expected wind speed for endurance adjustment.
    wind_speed_ms: float = Field(default=0.0, ge=0, le=30)

    # -- aircraft, for endurance analysis --
    all_up_weight_kg: float = Field(default=1.6, gt=0.2, le=25)
    battery_capacity_mah: float = Field(default=5000, gt=0)
    battery_cells: int = Field(default=6, ge=1, le=14)
    #: A timed hover at real all-up weight. Scales the endurance model to
    #: measured reality; without it the numbers are estimates from component
    #: figures and carry real uncertainty.
    measured_hover_min: float | None = Field(default=None, gt=0, le=120)


@app.get("/api/cameras")
def list_cameras() -> list[dict]:
    return [
        {
            "name": camera.name,
            "megapixels": round(camera.image_width_px * camera.image_height_px / 1e6, 1),
            "hfov_deg": round(camera.hfov_deg, 1),
        }
        for camera in CAMERAS.values()
    ]


@app.post("/api/plan")
def make_plan(request: PlanRequest) -> dict:
    """Turn a drawn polygon into a flight plan, with the numbers that matter.

    Called on every parameter change, so the operator sees ground sample
    distance, photo count, and flight time update as they drag a slider rather
    than discovering them after upload.
    """
    camera = CAMERAS.get(request.camera or "", PI_CAMERA_MODULE_3)

    try:
        pattern = Pattern(request.pattern)
    except ValueError:
        raise HTTPException(400, f"unknown pattern {request.pattern!r}")

    params = SurveyParams(
        altitude_m=request.altitude_m,
        front_overlap=request.front_overlap,
        side_overlap=request.side_overlap,
        ground_speed_ms=request.ground_speed_ms,
        heading_deg=request.heading_deg,
        auto_heading=request.auto_heading,
        pattern=pattern,
        keep_inside=request.keep_inside,
    )

    airframe = replace(DEADCAT_7IN, all_up_weight_kg=request.all_up_weight_kg)
    battery = Battery(
        capacity_mah=request.battery_capacity_mah, cells=request.battery_cells
    )
    if request.measured_hover_min:
        airframe = airframe.calibrated_to(request.measured_hover_min, battery)

    try:
        plan = plan_survey(
            [tuple(p) for p in request.polygon],
            camera,
            params,
            airframe=airframe,
            battery=battery,
        )
    except ValueError as error:
        raise HTTPException(400, str(error))

    wind_endurance = None
    wind_batteries = None
    if request.wind_speed_ms > 0 and plan.endurance_min is not None:
        gs = request.ground_speed_ms
        w = request.wind_speed_ms
        headwind_airspeed = gs + w
        tailwind_airspeed = max(0.1, gs - w)
        avg_power = (airframe.power_w(headwind_airspeed) + airframe.power_w(tailwind_airspeed)) / 2
        wind_endurance = battery.usable_energy_wh / avg_power * 60.0
        wind_batteries = (plan.duration_min) / wind_endurance

    # Preview the geofence the aircraft will be given, so the boundary is
    # visible while planning rather than a surprise after upload.
    ceiling = request.altitude_m + 30.0
    try:
        if request.keep_inside:
            # The drawn boundary itself, concavities intact.
            fence = build_fence([tuple(p) for p in request.polygon], ceiling)
        else:
            fence = build_fence_around_waypoints(
                [(w.lat, w.lon) for w in plan.waypoints], max_altitude_m=ceiling
            )

        outside = [
            w for w in plan.waypoints if not contains(fence, (w.lat, w.lon))
        ]
        fence_preview = {
            "vertices": [[lat, lon] for lat, lon in fence.vertices],
            "margin_m": fence.margin_m,
            "max_altitude_m": fence.max_altitude_m,
            "encloses_flight": not outside,
            "waypoints_outside": len(outside),
        }
    except ValueError:
        fence_preview = None

    return {
        "waypoints": [[w.lat, w.lon] for w in plan.waypoints],
        "photo_points": [[lat, lon] for lat, lon in plan.photo_points],
        "fence": fence_preview,
        "stats": {
            "area_acres": round(plan.area_acres, 2),
            "gsd_cm_per_px": round(plan.gsd_cm_per_px, 2),
            "line_count": plan.line_count,
            "photo_count": plan.photo_count,
            "path_length_m": round(plan.path_length_m),
            "duration_min": round(plan.duration_min, 1),
            "photo_spacing_m": round(plan.photo_spacing_m, 1),
            "line_spacing_m": round(plan.line_spacing_m, 1),
            "max_ground_speed_ms": round(
                camera.max_ground_speed_ms(request.altitude_m, request.front_overlap), 1
            ),
            "endurance_min": round(plan.endurance_min, 1),
            "batteries_needed": round(plan.batteries_needed, 2),
            "best_survey_speed_ms": round(plan.best_survey_speed_ms, 1),
            "calibrated": request.measured_hover_min is not None,
            "resolved_heading_deg": round(plan.resolved_heading_deg, 1),
            "wind_speed_ms": round(request.wind_speed_ms, 1),
            "wind_endurance_min": round(wind_endurance, 1) if wind_endurance else None,
            "wind_batteries_needed": round(wind_batteries, 2) if wind_batteries else None,
            "footprint_across_m": round(camera.footprint_m(request.altitude_m)[0], 2),
            "footprint_along_m": round(camera.footprint_m(request.altitude_m)[1], 2),
        },
        "warnings": plan.warnings,
    }


# -- survey sites ----------------------------------------------------------

SITES_DIR = DATA_ROOT / "_sites"

_SAFE_NAME = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9 _-]{0,58}[a-zA-Z0-9]$")


class SiteSave(BaseModel):
    name: str = Field(min_length=2, max_length=60)
    polygon: list[tuple[float, float]] = Field(min_length=3)
    altitude_m: float = Field(gt=0, le=500)
    front_overlap: float = Field(default=0.70, ge=0, lt=1)
    side_overlap: float = Field(default=0.70, ge=0, lt=1)
    ground_speed_ms: float = Field(default=8.0, gt=0, le=30)
    heading_deg: float = 0.0
    auto_heading: bool = False
    pattern: str = "nadir"
    keep_inside: bool = True
    all_up_weight_kg: float = Field(default=1.6, gt=0.2, le=25)
    measured_hover_min: float | None = None
    wind_speed_ms: float = Field(default=0.0, ge=0, le=30)
    companion_url: str = ""


def _site_file(name: str) -> Path:
    slug = re.sub(r"[^a-zA-Z0-9]+", "-", name.strip()).strip("-").lower()
    if not slug:
        raise HTTPException(400, "invalid site name")
    return SITES_DIR / f"{slug}.json"


@app.get("/api/sites")
def list_sites() -> list[dict]:
    if not SITES_DIR.is_dir():
        return []
    sites = []
    for f in sorted(SITES_DIR.glob("*.json")):
        try:
            sites.append(_json.loads(f.read_text()))
        except (ValueError, OSError):
            continue
    return sites


@app.post("/api/sites")
def save_site(request: SiteSave) -> dict:
    SITES_DIR.mkdir(parents=True, exist_ok=True)
    data = request.model_dump()
    path = _site_file(request.name)
    try:
        existing = _json.loads(path.read_text())["name"]
    except (OSError, ValueError, KeyError, TypeError):
        existing = request.name
    if existing != request.name:
        # "Field A" and "field-a" share a file, so this would replace the other one.
        raise HTTPException(409, f"that name is too close to {existing!r}. Choose another")
    path.write_text(_json.dumps(data, indent=2))
    return data


@app.delete("/api/sites/{name}")
def delete_site(name: str) -> dict:
    path = _site_file(name)
    if not path.is_file():
        raise HTTPException(404, "site not found")
    path.unlink()
    return {"deleted": name}


# -- offload and reconstruction --------------------------------------------

_offload_status: dict | None = None
_reconstruct_status: dict | None = None


class OffloadRequest(BaseModel):
    #: Blank for the latest flight.
    session: str = ""


@app.post("/api/offload")
def start_offload(request: OffloadRequest) -> dict:
    """Download photos from the companion to the local data directory."""
    global _offload_status
    client = _require_companion()

    if _offload_status and _offload_status.get("running"):
        raise HTTPException(409, "an offload is already running")

    _offload_status = {"running": True, "session": request.session,
                       "downloaded": 0, "skipped": 0, "failed": 0,
                       "total": 0, "bytes": 0, "complete": False, "error": None}

    import threading

    def run():
        global _offload_status
        try:
            def on_progress(index, total, transfer):
                if index == 1:
                    _offload_status["total"] += total
                if transfer.skipped:
                    _offload_status["skipped"] += 1
                elif transfer.ok:
                    _offload_status["downloaded"] += 1
                _offload_status["bytes"] += transfer.transferred_bytes

            # A flight split by a restart is several folders; fetch all of them.
            parts = client.find_flight(request.session)
            _offload_status["parts"] = parts
            _offload_status["session"] = parts[0]
            results = [
                client.download_session(part, DATA_ROOT, on_progress=on_progress)
                for part in parts
            ]
            _offload_status["complete"] = all(r.complete for r in results)
            _offload_status["downloaded"] = sum(r.downloaded for r in results)
            _offload_status["skipped"] = sum(r.skipped for r in results)
            _offload_status["failed"] = sum(len(r.failed) for r in results)
            summary = f"{parts[0]}: " + "; ".join(r.summary() for r in results)
            if len(parts) > 1:
                summary = f"One flight in {len(parts)} folders ({', '.join(parts)}): {summary}"
            _offload_status["summary"] = summary
        except Exception as e:
            _offload_status["error"] = str(e)
        finally:
            _offload_status["running"] = False

    threading.Thread(target=run, daemon=True).start()
    return _offload_status


@app.get("/api/offload/status")
def offload_status() -> dict:
    if _offload_status is None:
        return {"running": False}
    return _offload_status


class ReconstructRequest(BaseModel):
    project: str


@app.post("/api/reconstruct")
def start_reconstruct(request: ReconstructRequest) -> dict:
    """Start an ODM reconstruction for a project."""
    global _reconstruct_status

    if _reconstruct_status and _reconstruct_status.get("running"):
        raise HTTPException(409, "a reconstruction is already running")

    project_dir = (DATA_ROOT / request.project).resolve()
    if project_dir.parent != DATA_ROOT.resolve():
        raise HTTPException(400, "invalid project name")
    images_dir = project_dir / "images"
    if not images_dir.is_dir():
        raise HTTPException(404, "no images folder for this project")
    if problem := docker_problem():
        raise HTTPException(503, problem)

    _reconstruct_status = {"running": True, "project": request.project,
                           "stage": None, "description": "Starting",
                           "percent": 0, "complete": False, "error": None}

    import threading

    def run():
        global _reconstruct_status
        try:
            def on_progress(progress: Progress):
                _reconstruct_status["stage"] = progress.stage
                _reconstruct_status["description"] = progress.description
                _reconstruct_status["percent"] = progress.percent

            run_reconstruction(
                str(DATA_ROOT), request.project, on_progress=on_progress
            )
            _reconstruct_status["complete"] = True
            _reconstruct_status["percent"] = 100
            _reconstruct_status["description"] = "Done"
        except Exception as e:
            _reconstruct_status["error"] = str(e)
        finally:
            _reconstruct_status["running"] = False

    threading.Thread(target=run, daemon=True).start()
    return _reconstruct_status


@app.get("/api/reconstruct/status")
def reconstruct_status() -> dict:
    if _reconstruct_status is None:
        return {"running": False}
    return _reconstruct_status


# -- companion computer ----------------------------------------------------
#
# The laptop has no wire to the flight controller — only WiFi to the Pi. Every
# command and every scrap of telemetry therefore travels through the companion,
# and these endpoints are a thin proxy onto it. Keeping that boundary explicit
# stops the ground station quietly assuming a link it does not have.


class TelemetryRecorder:
    """Append-only JSONL writer for black-box telemetry recording."""

    def __init__(self, data_root: Path) -> None:
        self._dir = data_root / "_telemetry"
        self._handle = None
        self._path: Path | None = None

    @property
    def is_recording(self) -> bool:
        return self._handle is not None

    @property
    def path(self) -> Path | None:
        return self._path

    def start(self) -> Path:
        self.stop()
        self._dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self._path = self._dir / f"{stamp}.jsonl"
        self._handle = self._path.open("a", encoding="utf-8")
        return self._path

    def record(self, data: dict) -> None:
        if self._handle is None:
            return
        try:
            entry = {"t": datetime.now(timezone.utc).isoformat(), **data}
            self._handle.write(_json.dumps(entry, default=str) + "\n")
            self._handle.flush()
        except OSError:
            pass

    def stop(self) -> Path | None:
        path = self._path
        if self._handle is not None:
            try:
                self._handle.close()
            except OSError:
                pass
        self._handle = None
        self._path = None
        return path

    def list_recordings(self) -> list[dict]:
        if not self._dir.is_dir():
            return []
        recordings = []
        for f in sorted(self._dir.glob("*.jsonl"), reverse=True):
            stat = f.stat()
            recordings.append({
                "filename": f.name,
                "bytes": stat.st_size,
                "modified": datetime.fromtimestamp(stat.st_mtime, tz=timezone.utc).isoformat(),
            })
        return recordings


_recorder = TelemetryRecorder(DATA_ROOT)


class CompanionManager:
    """Holds the companion client and auto-reconnects in the background."""

    RECONNECT_INTERVAL = 5.0

    def __init__(self) -> None:
        self.client: CompanionClient | None = None
        self.url: str | None = None
        self._reconnecting = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def connect(self, url: str | None = None) -> tuple[CompanionClient, dict]:
        self.stop_reconnect()
        if url:
            client = CompanionClient(url)
        else:
            client = CompanionClient.discover()
            if client is None:
                raise LookupError(
                    "Could not find the companion computer. Check the Pi is "
                    "powered and on the same network, or give its address directly."
                )
        health = client.health()
        self.client = client
        self.url = client.base_url
        self._reconnecting = False
        self._start_watchdog()
        return client, health

    def disconnect(self) -> None:
        self.stop_reconnect()
        self.client = None
        self.url = None
        self._reconnecting = False

    def stop_reconnect(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        self._thread = None

    @property
    def is_reconnecting(self) -> bool:
        return self._reconnecting

    def _start_watchdog(self) -> None:
        self.stop_reconnect()
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._watchdog, name="companion-watchdog", daemon=True
        )
        self._thread.start()

    def _watchdog(self) -> None:
        while not self._stop.is_set():
            self._stop.wait(self.RECONNECT_INTERVAL)
            if self._stop.is_set():
                return
            client = self.client
            if client is None and self.url:
                self._try_reconnect()
            elif client is not None:
                try:
                    client.health()
                    self._reconnecting = False
                except CompanionError:
                    log.info("companion health check failed, will reconnect")
                    self.client = None
                    self._reconnecting = True

    def _try_reconnect(self) -> None:
        url = self.url
        if not url:
            return
        self._reconnecting = True
        try:
            client = CompanionClient(url)
            client.health()
            self.client = client
            self._reconnecting = False
            log.info("reconnected to companion at %s", url)
        except CompanionError:
            pass


_manager = CompanionManager()

if os.environ.get("DRONE_COMPANION_URL"):
    try:
        _manager.connect(os.environ["DRONE_COMPANION_URL"])
    except (CompanionError, LookupError):
        _manager.url = os.environ["DRONE_COMPANION_URL"]


class CompanionConnect(BaseModel):
    url: str | None = None


class MissionUpload(BaseModel):
    waypoints: list[tuple[float, float]]
    altitude_m: float
    trigger_distance_m: float
    ground_speed_ms: float = Field(default=8.0, gt=0, le=30)
    home: tuple[float, float] | None = None
    boundary: list[tuple[float, float]] | None = None
    fence_max_altitude_m: float | None = None


def _require_companion() -> CompanionClient:
    client = _manager.client
    if client is None:
        msg = "not connected to the companion computer"
        if _manager.is_reconnecting:
            msg += " (reconnecting…)"
        raise HTTPException(503, msg)
    return client


@app.post("/api/companion/connect")
def companion_connect(request: CompanionConnect) -> dict:
    """Attach to the Pi, by address or by looking for it on the network."""
    try:
        client, health = _manager.connect(request.url)
    except LookupError as error:
        raise HTTPException(404, str(error))
    except CompanionError as error:
        raise HTTPException(502, f"companion unreachable: {error}")
    _recorder.start()
    return {"url": client.base_url, "health": health}


@app.post("/api/companion/disconnect")
def companion_disconnect() -> dict:
    _manager.disconnect()
    _recorder.stop()
    return {"connected": False}


@app.get("/api/companion/status")
def companion_status() -> dict:
    """Live vehicle state. Polled by the map; a dropout is expected, not fatal."""
    client = _manager.client
    if client is None:
        result: dict = {"connected": False}
        if _manager.url:
            result["url"] = _manager.url
        if _manager.is_reconnecting:
            result["reconnecting"] = True
        return result
    try:
        status = client.status()
    except CompanionError as error:
        return {"connected": False, "error": str(error), "url": client.base_url,
                "reconnecting": _manager.is_reconnecting}
    result = {"connected": True, "url": client.base_url, **status}
    _recorder.record(result)
    return result


@app.get("/api/companion/preview")
def companion_preview() -> Response:
    """A single low-res JPEG frame from the Pi camera."""
    client = _require_companion()
    try:
        jpeg = client.preview()
        return Response(content=jpeg, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})
    except CompanionError as error:
        raise HTTPException(502, str(error))


class PreflightCheck(BaseModel):
    #: The survey as it would be uploaded, or None if nothing is planned.
    plan: MissionUpload | None = None
    estimated_photos: int = 0


@app.post("/api/companion/preflight")
def companion_preflight(request: PreflightCheck) -> dict:
    client = _require_companion()
    try:
        return client.preflight(
            request.plan.model_dump() if request.plan else None, request.estimated_photos
        )
    except CompanionError as error:
        raise HTTPException(502, str(error))


@app.post("/api/companion/mission")
def companion_mission(request: MissionUpload) -> dict:
    client = _require_companion()
    try:
        return client.upload_mission(
            [list(w) for w in request.waypoints],
            request.altitude_m,
            request.trigger_distance_m,
            list(request.home) if request.home else None,
            [list(v) for v in request.boundary] if request.boundary else None,
            request.ground_speed_ms,
            request.fence_max_altitude_m,
        )
    except CompanionError as error:
        raise HTTPException(502, str(error))


class ModeChange(BaseModel):
    mode: str


@app.post("/api/companion/mode")
def companion_mode(request: ModeChange) -> dict:
    """Switch flight mode on the aircraft: AUTO, LOITER, RTL, LAND, BRAKE."""
    client = _manager.client
    if client is None and _manager.url:
        client = CompanionClient(_manager.url)  # do not wait for the next reconnect
    try:
        return (client or _require_companion()).set_mode(request.mode)
    except CompanionError as error:
        raise HTTPException(502, str(error))


@app.get("/api/telemetry/recordings")
def list_recordings() -> list[dict]:
    return _recorder.list_recordings()


@app.get("/api/telemetry/recordings/{filename}")
def get_recording(filename: str) -> FileResponse:
    if "/" in filename or "\\" in filename or ".." in filename:
        raise HTTPException(400, "invalid filename")
    path = DATA_ROOT / "_telemetry" / filename
    if not path.is_file():
        raise HTTPException(404, "recording not found")
    return FileResponse(path, media_type="application/x-ndjson")


@app.get("/files/{project}/{path:path}")
def get_file(project: str, path: str) -> FileResponse:
    """Serve a product file out of a project directory."""
    return FileResponse(_safe_path(project, path))


app.mount("/", StaticFiles(directory=STATIC_DIR, html=True), name="static")
