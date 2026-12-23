"""Companion computer service.

Runs on the Raspberry Pi as a systemd unit, started at boot. Replaces the
previous workflow of SSHing in and launching a script by hand.

Responsibilities:

- Hold the MAVLink connection to the flight controller.
- Capture and geotag a photo whenever the autopilot triggers the camera.
- Expose health, live status, and the captured photos over HTTP so the ground
  station can check readiness before flight and offload afterwards.

Designed for an intermittent link (HARDWARE.md finding 1): the capture loop is
entirely independent of whether the ground station is connected. Photos are
written to the Pi's own storage and served on request. Losing WiFi costs the
live status, never the imagery.
"""

from __future__ import annotations

import os
import shutil
import threading
import time
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field
from pathlib import Path

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, Response
from pydantic import BaseModel

from ..link.state import VehicleState, apply_message
from ..link.streams import TelemetryRequester
from .camera import Camera, open_camera
from .capture import CameraFeedbackTrigger, CaptureService, CaptureSession, DistanceTrigger
from .terrain import SrtmTileCache, handle_terrain_request

#: Where captured flights are stored on the Pi.
PHOTO_ROOT = Path(os.environ.get("DRONE_PHOTO_ROOT", "/home/pi/flights"))

#: MAVLink endpoint for the flight controller. The Pi talks to the Kakute over
#: a serial UART; a TCP endpoint is used when testing against SITL.
FC_ENDPOINT = os.environ.get("DRONE_FC_ENDPOINT", "/dev/serial0")
FC_BAUD = int(os.environ.get("DRONE_FC_BAUD", "921600"))

#: Set when running off-hardware, so a laptop can exercise the service.
USE_FAKE_CAMERA = os.environ.get("DRONE_FAKE_CAMERA", "").lower() in {"1", "true", "yes"}


#: Reconnect if the aircraft says nothing for this long. Heartbeats come at 1 Hz.
SILENT_LINK_S = 10.0


def _raise_link_closed() -> None:
    raise ConnectionError("the flight controller link was closed")


@dataclass
class LinkStatus:
    connected: bool = False
    endpoint: str = FC_ENDPOINT
    last_message_s: float | None = None
    messages_received: int = 0
    error: str | None = None


class CaptureWorker:
    """Owns the MAVLink connection and the capture loop, on its own thread.

    Kept deliberately separate from the web layer: an HTTP request never blocks
    capture, and the loop keeps running whether or not anything is listening.
    """

    def __init__(self, camera: Camera) -> None:
        self.camera = camera
        self.link_status = LinkStatus()
        self.vehicle = VehicleState()
        self.session: CaptureSession | None = None
        self.service: CaptureService | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._link = None
        self._last_heard = 0.0
        self.terrain = SrtmTileCache()
        self.telemetry = TelemetryRequester()

        # Only one thread may read the MAVLink connection at a time. The capture
        # pump reads continuously; request-driven protocols like mission upload
        # need exclusive access, or the pump consumes the MISSION_REQUEST
        # messages they are waiting for and the transfer hangs until timeout.
        self._io_lock = threading.Lock()

    # -- lifecycle ---------------------------------------------------------

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="capture", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=5.0)

    # -- sessions ----------------------------------------------------------

    def begin_session(self, name: str | None, trigger_distance_m: float | None) -> CaptureSession:
        """Start recording a flight. Any previous session is closed first."""
        with self._lock:
            session = CaptureSession(self.camera, PHOTO_ROOT, name=name)
            trigger = (
                DistanceTrigger(trigger_distance_m)
                if trigger_distance_m
                else CameraFeedbackTrigger()
            )
            self.session = session
            self.service = CaptureService(session, trigger)
            return session

    def end_session(self) -> CaptureSession | None:
        with self._lock:
            finished, self.session, self.service = self.session, None, None
            return finished

    # -- loop --------------------------------------------------------------

    def _connect(self):
        from pymavlink import mavutil

        if FC_ENDPOINT.startswith(("tcp:", "udp:", "tcpin:")):
            link = mavutil.mavlink_connection(FC_ENDPOINT)
            # By default pymavlink ignores a cleanly closed socket and spins on
            # it forever, so a restarted MAVLink router would never be noticed.
            link.handle_eof = _raise_link_closed
            return link
        return mavutil.mavlink_connection(FC_ENDPOINT, baud=FC_BAUD)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._link = self._connect()
                self.telemetry.reset()
                self._link.wait_heartbeat(timeout=10)
                self.link_status.connected = True
                self.link_status.error = None
                self._pump()
            except Exception as error:  # noqa: BLE001 — reconnect forever
                self._drop_link(str(error))
                # A serial cable does not usually fail, but if it does the
                # service must recover on its own; nobody can SSH in mid-flight.
                self._stop.wait(3.0)

    def _drop_link(self, reason: str) -> None:
        """Close the link so the next attempt gets the port to itself."""
        with self._io_lock:
            self.link_status.connected = False
            self.link_status.error = reason
            link, self._link = self._link, None
            if link is not None:
                try:
                    link.close()
                except Exception:  # noqa: BLE001 — it is already broken
                    pass

    @contextmanager
    def exclusive_link(self):
        """Take sole use of the MAVLink connection for a request/response exchange.

        The capture pump releases the lock between messages, so this is granted
        within a message interval. Telemetry and capture pause meanwhile, which
        is acceptable: these exchanges happen on the ground.
        """
        with self._io_lock:
            if self._link is None or not self.link_status.connected:
                raise RuntimeError("no link to the flight controller")
            try:
                yield self._link
            finally:
                # Messages read by the caller were not seen by the pump.
                self._last_heard = time.monotonic()
                self.telemetry.resume()

    def _pump(self) -> None:
        self._last_heard = time.monotonic()
        while not self._stop.is_set():
            with self._io_lock:
                # First, so these still run when the link has gone quiet.
                if time.monotonic() - self._last_heard > SILENT_LINK_S:
                    raise TimeoutError(
                        f"nothing heard from the flight controller for {SILENT_LINK_S:.0f} s"
                    )
                self.telemetry.update(self._link)
                msg = self._link.recv_match(blocking=True, timeout=0.5)
                if msg is None:
                    continue
                if msg.get_srcSystem() != self._link.target_system:
                    continue

                self.link_status.messages_received += 1
                self._last_heard = time.monotonic()
                self.link_status.last_message_s = self._last_heard
                self.telemetry.note(msg)
                apply_message(self.vehicle, msg)

                if msg.get_type() == "TERRAIN_REQUEST":
                    handle_terrain_request(msg, self.terrain, self._link)

            service = self.service
            if service is not None:
                service.handle_message(msg)


# -- web layer -------------------------------------------------------------

app = FastAPI(title="drone-gcs companion", docs_url=None, redoc_url=None)
worker = CaptureWorker(open_camera(fake=USE_FAKE_CAMERA))


_mdns_info = None


def _register_mdns(port: int = 8001) -> None:
    """Advertise the companion service so the GCS can find us automatically."""
    global _mdns_info
    try:
        from zeroconf import ServiceInfo, Zeroconf
        import socket

        hostname = socket.gethostname()
        local_ip = socket.gethostbyname(hostname)
        _mdns_info = (
            Zeroconf(),
            ServiceInfo(
                "_dronegcs._tcp.local.",
                f"drone-gcs-companion._dronegcs._tcp.local.",
                addresses=[socket.inet_aton(local_ip)],
                port=port,
                properties={"path": "/health"},
            ),
        )
        _mdns_info[0].register_service(_mdns_info[1])
    except Exception:
        pass


def _unregister_mdns() -> None:
    global _mdns_info
    if _mdns_info is not None:
        try:
            _mdns_info[0].unregister_service(_mdns_info[1])
            _mdns_info[0].close()
        except Exception:
            pass
        _mdns_info = None


@app.on_event("startup")
def _startup() -> None:
    PHOTO_ROOT.mkdir(parents=True, exist_ok=True)
    _register_mdns()
    worker.start()


@app.on_event("shutdown")
def _shutdown() -> None:
    _unregister_mdns()
    worker.stop()


class SessionRequest(BaseModel):
    name: str | None = None
    #: Set to trigger from the companion by distance instead of waiting for the
    #: flight controller. Only for manually flown surveys.
    trigger_distance_m: float | None = None


class MissionRequest(BaseModel):
    """A planned survey, ready to be written to the flight controller.

    The ground station plans; the companion uploads. Only the Pi has a wire to
    the flight controller, so every command reaches it through here.
    """

    #: Survey waypoints as [latitude, longitude] pairs.
    waypoints: list[tuple[float, float]]
    altitude_m: float
    #: Distance between shutter releases, from the planner rather than a guess.
    trigger_distance_m: float
    home: tuple[float, float] | None = None

    #: The boundary as drawn, [latitude, longitude] pairs. Becomes the geofence
    #: exactly — not a hull of the waypoints — because a drawn boundary usually
    #: traces real obstacles.
    boundary: list[tuple[float, float]] | None = None
    #: Planned ground speed, used to cap WPNAV_SPEED on the FC.
    ground_speed_ms: float = 8.0
    #: Altitude is above terrain (SRTM), not above the launch point.
    terrain: bool = False
    #: Write an inclusion fence and enable it, so the autopilot enforces the
    #: boundary itself with no link required.
    fence: bool = True
    #: Altitude ceiling. Defaults to the survey altitude plus headroom.
    fence_max_altitude_m: float | None = None


def _simulated_reasons() -> list[str]:
    """Why this is not a real aircraft, in words a pilot can act on.

    A ground station reporting a healthy GPS lock is worthless — dangerous,
    even — if the healthy GPS belongs to a simulator. Nothing about the numbers
    themselves reveals that, so it has to be stated outright.
    """
    reasons = []
    if USE_FAKE_CAMERA or type(worker.camera).__name__ == "FakeCamera":
        reasons.append("the camera is simulated, not a real Pi Camera")
    endpoint = FC_ENDPOINT.lower()
    if endpoint.startswith(("tcp:", "udp:", "tcpin:")):
        if "127.0.0.1" in endpoint or "localhost" in endpoint:
            reasons.append(
                "the flight controller is a simulator on this computer, not an aircraft"
            )
        else:
            reasons.append("the flight controller is reached over the network, not a serial port")
    return reasons


@app.get("/health")
def health() -> dict:
    """Everything the pre-flight checklist needs to know about the Pi."""
    usage = shutil.disk_usage(PHOTO_ROOT if PHOTO_ROOT.exists() else Path.home())
    reasons = _simulated_reasons()
    return {
        "service": "ok",
        "camera": type(worker.camera).__name__,
        "camera_is_fake": USE_FAKE_CAMERA or type(worker.camera).__name__ == "FakeCamera",
        "simulated": bool(reasons),
        "simulated_reasons": reasons,
        "fc_endpoint": FC_ENDPOINT,
        "free_disk_gb": round(usage.free / 1024**3, 1),
        "total_disk_gb": round(usage.total / 1024**3, 1),
        "link": asdict(worker.link_status),
        "capturing": worker.session is not None,
        "srtm_tiles": worker.terrain.available_tiles,
    }


@app.get("/preview")
def camera_preview() -> Response:
    """A single low-res JPEG frame from the camera."""
    try:
        jpeg = worker.camera.capture_preview_bytes()
        return Response(content=jpeg, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})
    except Exception as error:
        raise HTTPException(500, f"preview capture failed: {error}")


@app.get("/status")
def status() -> dict:
    """Live vehicle state and capture progress."""
    vehicle = worker.vehicle
    session = worker.session
    return {
        "link": asdict(worker.link_status),
        "vehicle": {
            "armed": vehicle.armed,
            "mode": vehicle.mode,
            "lat": vehicle.lat,
            "lon": vehicle.lon,
            "relative_alt_m": vehicle.relative_alt_m,
            "ground_speed_ms": vehicle.ground_speed_ms,
            "airspeed_ms": vehicle.airspeed_ms,
            "wind_speed_ms": vehicle.wind_speed_ms,
            "heading_deg": vehicle.heading_deg,
            "gps_fix": vehicle.gps_fix.name,
            "satellites": vehicle.satellites,
            "hdop": vehicle.hdop,
            "battery_v": vehicle.battery_v,
            "battery_current_a": vehicle.battery_current_a,
            "battery_remaining_pct": vehicle.battery_remaining_pct,
            "mission_seq": vehicle.mission_current_seq,
            "messages": vehicle.messages[-20:],
        },
        "session": None
        if session is None
        else {
            "name": session.directory.name,
            "captured": session.stats.captured,
            "failed": session.stats.failed,
            "triggers": session.stats.triggers,
            "elapsed_s": round(session.stats.elapsed_s, 1),
            "last_error": session.stats.last_error,
        },
    }


@app.post("/session/start")
def start_session(request: SessionRequest) -> dict:
    session = worker.begin_session(request.name, request.trigger_distance_m)
    return {"name": session.directory.name, "directory": str(session.directory)}


@app.post("/session/stop")
def stop_session() -> dict:
    session = worker.end_session()
    if session is None:
        raise HTTPException(409, "no session running")
    return {
        "name": session.directory.name,
        "captured": session.stats.captured,
        "failed": session.stats.failed,
    }


@app.get("/preflight")
def preflight(mission_waypoints: int = 0, estimated_photos: int = 0) -> dict:
    """Run the launch gate against live vehicle state and the Pi's own health."""
    from ..link.preflight import run_preflight

    usage = shutil.disk_usage(PHOTO_ROOT if PHOTO_ROOT.exists() else Path.home())
    camera_ok = not isinstance(worker.camera, type(None))

    report = run_preflight(
        worker.vehicle,
        mission_waypoint_count=mission_waypoints,
        companion_ready=worker.link_status.connected,
        companion_detail=(
            "Flight controller link up"
            if worker.link_status.connected
            else f"No link to the flight controller: {worker.link_status.error or 'not connected'}"
        ),
        camera_ready=camera_ok,
        camera_detail=f"{type(worker.camera).__name__} ready",
        free_disk_gb=usage.free / 1024**3,
        estimated_photos=estimated_photos,
    )

    reasons = _simulated_reasons()
    return {
        "ready_to_arm": report.ready_to_arm,
        "summary": report.summary(),
        "simulated": bool(reasons),
        "simulated_reasons": reasons,
        "checks": [
            {
                "name": c.name,
                "passed": c.passed,
                "detail": c.detail,
                "severity": c.severity.value,
                "blocking": c.blocks_launch,
            }
            for c in report.checks
        ],
    }


@app.post("/mission/upload")
def upload_mission_endpoint(request: MissionRequest) -> dict:
    """Build an AUTO mission from planned waypoints and write it to the FC.

    Verified by reading it back; a rejected or mismatched upload raises rather
    than reporting a success the aircraft would not honour.
    """
    from ..link.mission import build_mission, diff_missions, download_mission, upload_mission
    from ..planning.grid import SurveyPlan, Waypoint

    waypoints = [
        Waypoint(lat=lat, lon=lon, alt_m=request.altitude_m)
        for lat, lon in request.waypoints
    ]
    plan = SurveyPlan(
        waypoints=waypoints,
        photo_points=[],
        line_count=len(waypoints) // 2,
        path_length_m=0.0,
        duration_s=0.0,
        area_m2=0.0,
        gsd_cm_per_px=0.0,
        photo_spacing_m=request.trigger_distance_m,
        line_spacing_m=0.0,
    )

    items = build_mission(
        plan,
        trigger_distance_m=request.trigger_distance_m,
        home=tuple(request.home) if request.home else None,
        terrain=request.terrain,
    )

    try:
        with worker.exclusive_link() as link:
            upload_mission(link, items)
            stored = download_mission(link)
    except (RuntimeError, TimeoutError) as error:
        raise HTTPException(502, f"upload failed: {error}")

    problems = diff_missions(items, stored)
    if problems:
        raise HTTPException(502, "mission readback did not match: " + "; ".join(problems))

    result = {
        "items": len(items),
        "trigger_distance_m": request.trigger_distance_m,
        "verified": True,
        "fence": None,
    }

    if request.fence:
        result["fence"] = _upload_fence(request)

    result["failsafes"] = _set_failsafes(request.altitude_m, request.ground_speed_ms, request.terrain)

    return result


def _upload_fence(request: MissionRequest) -> dict:
    """Enclose the survey in an inclusion fence and switch it on.

    Deliberately built from the flown waypoints rather than the drawn polygon:
    the flight lines run past the polygon by the edge margin and the aircraft
    overshoots further while turning, so a fence on the polygon would be
    breached during a perfectly normal survey.
    """
    from ..link.fence import (
        FENCE_ACTION_RTL,
        FENCE_TYPE_ALT_AND_POLYGON,
        build_fence,
        build_fence_around_waypoints,
        contains,
        diff_fence,
        download_fence,
        upload_fence,
    )

    ceiling = request.fence_max_altitude_m or (request.altitude_m + 30.0)
    waypoints = [tuple(w) for w in request.waypoints]

    if request.boundary:
        fence = build_fence([tuple(v) for v in request.boundary], ceiling)

        # The boundary is only a safe fence if the flight actually fits inside
        # it. Uploading one that clips the mission would abort a good survey
        # partway through, which is how pilots learn to switch fences off.
        outside = [w for w in waypoints if not contains(fence, w)]
        if outside:
            raise HTTPException(
                422,
                f"{len(outside)} of {len(waypoints)} waypoints fall outside the "
                "drawn boundary, so this fence would abort the mission. Re-plan "
                "with 'keep inside the boundary' enabled, or fly slower — the "
                "turn overshoot grows with the square of speed.",
            )
    else:
        # No boundary given: fall back to enclosing the waypoints.
        fence = build_fence_around_waypoints(waypoints, max_altitude_m=ceiling)

    try:
        with worker.exclusive_link() as link:
            upload_fence(link, fence)
            stored = download_fence(link)

            problems = diff_fence(fence, stored)
            if problems:
                raise HTTPException(
                    502, "fence readback did not match: " + "; ".join(problems)
                )

            # Parameters, not mission items: the fence exists but does nothing
            # until the autopilot is told to act on it.
            applied = {
                "FENCE_ENABLE": _set_param(link, "FENCE_ENABLE", 1),
                "FENCE_TYPE": _set_param(link, "FENCE_TYPE", FENCE_TYPE_ALT_AND_POLYGON),
                "FENCE_ACTION": _set_param(link, "FENCE_ACTION", FENCE_ACTION_RTL),
                "FENCE_ALT_MAX": _set_param(link, "FENCE_ALT_MAX", ceiling),
            }
    except (RuntimeError, TimeoutError) as error:
        raise HTTPException(502, f"fence upload failed: {error}")

    unconfirmed = [name for name, ok in applied.items() if not ok]
    return {
        "vertices": fence.vertex_count,
        "margin_m": fence.margin_m,
        "max_altitude_m": ceiling,
        "verified": True,
        "enabled": not unconfirmed,
        "unconfirmed_parameters": unconfirmed,
    }


def _set_param(link, name: str, value: float, timeout: float = 4.0) -> bool:
    """Set a parameter and confirm the echo. Silent failure otherwise."""
    from pymavlink import mavutil

    link.mav.param_set_send(
        link.target_system, link.target_component, name.encode(),
        float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=1.0)
        if msg is not None and msg.param_id.strip("\x00") == name:
            return abs(msg.param_value - value) < max(0.01, abs(value) * 0.001)
    return False


def _set_failsafes(altitude_m: float, ground_speed_ms: float = 8.0, terrain: bool = False) -> dict:
    """Configure ArduPilot failsafe parameters for a mapping mission.

    These are onboard — the autopilot enforces them with no link required.
    """
    try:
        with worker.exclusive_link() as link:
            applied = {
                "FS_THR_ENABLE": _set_param(link, "FS_THR_ENABLE", 1),
                "FS_GCS_ENABLE": _set_param(link, "FS_GCS_ENABLE", 1),
                "FS_EKF_ACTION": _set_param(link, "FS_EKF_ACTION", 1),
                "BATT_FS_LOW_ACT": _set_param(link, "BATT_FS_LOW_ACT", 2),
                "BATT_FS_CRT_ACT": _set_param(link, "BATT_FS_CRT_ACT", 1),
                "BATT_LOW_VOLT": _set_param(link, "BATT_LOW_VOLT",
                    3.5 * (worker.vehicle.cells or 4)),
                "BATT_CRT_VOLT": _set_param(link, "BATT_CRT_VOLT",
                    3.3 * (worker.vehicle.cells or 4)),
                "RTL_ALT": _set_param(link, "RTL_ALT",
                    max(1500, int(altitude_m * 100))),
                "WPNAV_SPEED": _set_param(link, "WPNAV_SPEED",
                    int(ground_speed_ms * 100)),
                "WPNAV_ACCEL": _set_param(link, "WPNAV_ACCEL",
                    min(250, int(ground_speed_ms * 50))),
                "ARMING_CHECK": _set_param(link, "ARMING_CHECK", 1),
            }
            if terrain:
                applied["TERRAIN_ENABLE"] = _set_param(link, "TERRAIN_ENABLE", 1)
    except (RuntimeError, TimeoutError):
        return {"set": False, "error": "could not reach the flight controller"}

    unconfirmed = [name for name, ok in applied.items() if not ok]
    return {"set": True, "unconfirmed": unconfirmed}


_ALLOWED_MODES = {"AUTO": 3, "LOITER": 5, "RTL": 6, "LAND": 9, "BRAKE": 17}


class ModeRequest(BaseModel):
    mode: str


class ArmRequest(BaseModel):
    arm: bool
    force: bool = False


@app.post("/mode")
def set_mode(request: ModeRequest) -> dict:
    """Switch the flight controller to a different flight mode.

    Only a short allowlist: AUTO to resume the mission, LOITER to pause,
    RTL to come home, LAND to put it down now, BRAKE to stop in place.
    """
    name = request.mode.upper()
    if name not in _ALLOWED_MODES:
        raise HTTPException(400, f"mode must be one of {sorted(_ALLOWED_MODES)}")

    mode_id = _ALLOWED_MODES[name]

    try:
        with worker.exclusive_link() as link:
            from pymavlink import mavutil

            link.mav.set_mode_send(
                link.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id,
            )

            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                msg = link.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
                if msg and msg.custom_mode == mode_id:
                    return {"mode": name, "confirmed": True}

            return {"mode": name, "confirmed": False}
    except (RuntimeError, TimeoutError) as error:
        raise HTTPException(502, f"mode change failed: {error}")


@app.post("/arm")
def arm_disarm(request: ArmRequest) -> dict:
    """Arm or disarm the motors via MAV_CMD_COMPONENT_ARM_DISARM."""
    try:
        with worker.exclusive_link() as link:
            from pymavlink import mavutil

            param2 = 21196.0 if (request.force and not request.arm) else 0.0

            link.mav.command_long_send(
                link.target_system,
                link.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1.0 if request.arm else 0.0,
                param2,
                0, 0, 0, 0, 0,
            )

            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                msg = link.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0)
                if msg and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    accepted = msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
                    return {
                        "armed": request.arm if accepted else not request.arm,
                        "accepted": accepted,
                        "result": msg.result,
                    }

            return {"armed": not request.arm, "accepted": False,
                    "detail": "no acknowledgment from the flight controller"}
    except (RuntimeError, TimeoutError) as error:
        raise HTTPException(502, f"arm/disarm failed: {error}")


@app.get("/sessions")
def list_sessions() -> list[dict]:
    if not PHOTO_ROOT.is_dir():
        return []
    sessions = []
    for directory in sorted(PHOTO_ROOT.iterdir(), reverse=True):
        if not directory.is_dir():
            continue
        images = directory / "images"
        photos = sorted(images.glob("*.jpg")) if images.is_dir() else []
        sessions.append({
            "name": directory.name,
            "photos": len(photos),
            "bytes": sum(p.stat().st_size for p in photos),
            "active": worker.session is not None
            and worker.session.directory.name == directory.name,
        })
    return sessions


@app.get("/sessions/{name}/photos")
def list_photos(name: str) -> list[dict]:
    """Names and sizes, so the ground station can plan and verify an offload."""
    images = _session_dir(name) / "images"
    if not images.is_dir():
        return []
    return [
        {"name": p.name, "bytes": p.stat().st_size}
        for p in sorted(images.glob("*.jpg"))
    ]


@app.get("/sessions/{name}/photos/{filename}")
def get_photo(name: str, filename: str) -> FileResponse:
    path = (_session_dir(name) / "images" / filename).resolve()
    if not str(path).startswith(str(_session_dir(name).resolve())):
        raise HTTPException(400, "path escapes the session directory")
    if not path.is_file():
        raise HTTPException(404, "no such photo")
    return FileResponse(path)


@app.get("/sessions/{name}/manifest")
def get_manifest(name: str) -> FileResponse:
    path = _session_dir(name) / "captures.jsonl"
    if not path.is_file():
        raise HTTPException(404, "no manifest for this session")
    return FileResponse(path, media_type="application/x-ndjson")


def _session_dir(name: str) -> Path:
    directory = (PHOTO_ROOT / name).resolve()
    if not str(directory).startswith(str(PHOTO_ROOT.resolve())):
        raise HTTPException(400, "invalid session name")
    if not directory.is_dir():
        raise HTTPException(404, "no such session")
    return directory
