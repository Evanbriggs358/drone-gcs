"""Capture service: take a photo when the flight controller says to, and geotag it.

The flight controller owns the survey (SPEC §2.1). It flies the grid and decides
when photos happen, via ``CAM_TRIGG_DIST`` in the uploaded mission. This service
listens for those decisions and does the actual capturing.

Trigger sources are pluggable:

- :class:`CameraFeedbackTrigger` — ArduPilot announces each trigger in a
  ``CAMERA_FEEDBACK`` message that **carries the position and attitude at the
  moment of the trigger**. The geotag therefore comes from the trigger event
  itself rather than a separate position query made afterwards, which is
  strictly more accurate than polling. No extra wiring.
- :class:`DistanceTrigger` — the companion computes distance travelled and fires
  independently, as the previous ``capture_daemon.py`` did. Kept as a fallback
  for a flight controller not configured to trigger, and because it is the only
  option if the mission is flown manually.

A capture failure never aborts a mission: it is counted, logged, and the next
trigger is handled normally. Losing one frame costs some overlap; aborting costs
the whole flight.
"""

from __future__ import annotations

import json
import logging
import os
import queue
import threading
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Protocol

from ..planning.geo import haversine_m
from .camera import Camera
from .geotag import GeoTag, write_geotag
from .camera_guard import GuardedCamera
from .sessions import GAP_SOURCE, EarlierParts, SessionInfo, next_number

log = logging.getLogger(__name__)

#: A photo starting later than this after its trigger is skipped. The aircraft has
#: moved on, so the photo would be tagged with a place it does not show. At 8 m/s
#: one second is 8 m. Provisional: choose the real value from the delays recorded
#: in captures.jsonl once the camera has been timed on the Pi.
MAX_TRIGGER_DELAY_S = float(os.environ.get("DRONE_MAX_TRIGGER_DELAY_S", "1.0"))


@dataclass(frozen=True)
class TriggerEvent:
    """A decision to capture, with the vehicle state at that instant."""

    lat: float
    lon: float
    #: Metres above mean sea level — what goes into EXIF.
    alt_msl_m: float
    #: Metres above the launch point, kept for flight review.
    alt_rel_m: float | None = None
    yaw_deg: float | None = None
    roll_deg: float | None = None
    pitch_deg: float | None = None
    #: The autopilot's own image counter, where it provides one.
    image_index: int | None = None
    source: str = "unknown"


def _yaw_from_quaternion(q) -> float | None:
    """Compass heading in degrees from a MAVLink attitude quaternion [w,x,y,z]."""
    from math import atan2, degrees

    if q is None or len(q) < 4:
        return None
    w, x, y, z = (float(v) for v in q[:4])
    if w == 0.0 and x == 0.0 and y == 0.0 and z == 0.0:
        return None
    yaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return degrees(yaw) % 360.0


class TriggerSource(Protocol):
    """Turns a stream of MAVLink messages into capture decisions."""

    def feed(self, msg) -> TriggerEvent | None:
        """Return a :class:`TriggerEvent` if this message means "capture now"."""


class CameraFeedbackTrigger:
    """Fires when the autopilot reports having triggered the camera.

    Requires ``CAM1_TYPE`` set so the autopilot has a camera backend, and
    ``CAM_TRIGG_DIST`` set by the mission.

    Handles **both** announcement messages, because which one an aircraft emits
    depends on its firmware version and camera backend:

    - ``CAMERA_FEEDBACK`` — ArduPilot's own message, with Euler attitude.
    - ``CAMERA_IMAGE_CAPTURED`` — the standard MAVLink message used by newer
      firmware, with attitude as a quaternion and altitudes in millimetres.

    Supporting only one would work on the bench and then silently capture
    nothing on an aircraft running the other.
    """

    source = "camera_feedback"

    def feed(self, msg) -> TriggerEvent | None:
        kind = msg.get_type()

        if kind == "CAMERA_FEEDBACK":
            return TriggerEvent(
                # Note the field is `lng` here, not `lon` as elsewhere.
                lat=msg.lat / 1e7,
                lon=msg.lng / 1e7,
                alt_msl_m=float(msg.alt_msl),
                alt_rel_m=float(msg.alt_rel),
                yaw_deg=float(msg.yaw) % 360.0,
                roll_deg=float(msg.roll),
                pitch_deg=float(msg.pitch),
                image_index=int(msg.img_idx),
                source=self.source,
            )

        if kind == "CAMERA_IMAGE_CAPTURED":
            # capture_result < 0 means the camera reported a failed capture.
            if getattr(msg, "capture_result", 1) < 0:
                return None
            return TriggerEvent(
                lat=msg.lat / 1e7,
                lon=msg.lon / 1e7,
                alt_msl_m=msg.alt / 1000.0,
                alt_rel_m=msg.relative_alt / 1000.0,
                yaw_deg=_yaw_from_quaternion(msg.q),
                image_index=int(msg.image_index),
                source="camera_image_captured",
            )

        return None


class DistanceTrigger:
    """Fires every ``interval_m`` of travel, computed on the companion.

    Position and attitude are accumulated from the telemetry stream, so unlike
    :class:`CameraFeedbackTrigger` the geotag is assembled from the most recent
    messages rather than from a single event. Good enough at survey speeds, but
    less exact.
    """

    source = "distance"

    def __init__(self, interval_m: float) -> None:
        if interval_m <= 0:
            raise ValueError(f"interval_m must be positive, got {interval_m}")
        self.interval_m = interval_m
        self._last_fix: tuple[float, float] | None = None
        self._yaw: float | None = None

    def feed(self, msg) -> TriggerEvent | None:
        kind = msg.get_type()

        if kind == "ATTITUDE":
            from math import degrees

            self._yaw = degrees(msg.yaw) % 360.0
            return None

        if kind != "GLOBAL_POSITION_INT":
            return None

        position = (msg.lat / 1e7, msg.lon / 1e7)

        if self._last_fix is not None:
            if haversine_m(self._last_fix, position) < self.interval_m:
                return None

        self._last_fix = position
        return TriggerEvent(
            lat=position[0],
            lon=position[1],
            alt_msl_m=msg.alt / 1000.0,
            alt_rel_m=msg.relative_alt / 1000.0,
            yaw_deg=self._yaw,
            source=self.source,
        )


@dataclass
class CaptureStats:
    captured: int = 0
    #: Triggers that produced no photo, for whatever reason.
    failed: int = 0
    #: Counted as they arrive, so a stuck camera shows as triggers with no photos.
    triggers: int = 0
    started_at: float = field(default_factory=time.monotonic)
    last_error: str | None = None

    @property
    def elapsed_s(self) -> float:
        return time.monotonic() - self.started_at

    @property
    def pending(self) -> int:
        return self.triggers - self.captured - self.failed


def _new_directory(root: Path, name: str) -> Path:
    """Create a folder that did not exist before, adding a number if needed.

    A Pi has no battery-backed clock, so without internet it can boot with an old
    time and produce a name it has already used. Photos are numbered from 1 in
    each session, so reusing a folder would overwrite an earlier flight.
    """
    root.mkdir(parents=True, exist_ok=True)
    attempt = 1
    while True:
        directory = root / (name if attempt == 1 else f"{name}_{attempt}")
        try:
            directory.mkdir()
            return directory
        except FileExistsError:
            attempt += 1


class CaptureSession:
    """One flight's worth of captures, written to a timestamped folder.

    Alongside the images it writes ``captures.jsonl`` — one record per trigger,
    including failures. That manifest is what the ground station uses afterwards
    to check coverage and to notice photos the autopilot asked for but which
    never made it to disk.
    """

    def __init__(
        self,
        camera: Camera,
        output_root: str | Path,
        name: str | None = None,
        filename_prefix: str = "IMG",
        armed: bool = False,
        earlier: EarlierParts | None = None,
    ) -> None:
        self.camera = camera
        number = next_number(Path(output_root))
        stamp = name or datetime.now(timezone.utc).strftime("%Y-%m-%d_%H%M%S")
        self.directory = _new_directory(Path(output_root), stamp)
        self.images_dir = self.directory / "images"
        self.images_dir.mkdir()
        # Photos are finished here, then moved, so images/ never holds half a photo.
        self.partial_dir = self.directory / "partial"
        #: Earlier folders of the same flight, when the service restarted mid-air.
        self.earlier = earlier
        self.info = SessionInfo(
            number=number,
            flight=earlier.info.flight if earlier else self.directory.name,
            part=earlier.info.part + 1 if earlier else 1,
            armed=armed,
        )
        self.info.save(self.directory)
        self.manifest_path = self.directory / "captures.jsonl"
        self.filename_prefix = filename_prefix
        self.stats = CaptureStats()

    def mark_armed(self) -> None:
        """This session turned out to be a flight, not shots on the bench."""
        self.info.armed = True
        self.info.save(self.directory)

    def separate(self) -> None:
        """Undo joining an earlier flight that turned out to be a different one."""
        self.earlier = None
        self.info.flight, self.info.part = self.directory.name, 1
        self.info.save(self.directory)

    def finish(self) -> None:
        """Mark the flight as properly ended, so a restart does not continue it."""
        self.info.closed = True
        self.info.save(self.directory)
        try:
            self.partial_dir.rmdir()  # only succeeds when empty
        except OSError:
            pass

    def save_plan(self, plan: dict) -> None:
        """Keep the planned survey with its photos, for the coverage check."""
        with (self.directory / "plan.json").open("w", encoding="utf-8") as handle:
            json.dump(plan, handle)
            handle.flush()
            os.fsync(handle.fileno())

    def register(self, count: int = 1) -> int:
        """Count triggers as they arrive. Returns the first one's number."""
        first = self.stats.triggers + 1
        self.stats.triggers += count
        return first

    def miss(
        self,
        event: TriggerEvent,
        reason: str,
        sequence: int | None = None,
        delay_s: float | None = None,
    ) -> None:
        """Record a trigger that no photo was taken for."""
        if sequence is None:
            sequence = self.register()
        self.stats.failed += 1
        self.stats.last_error = reason
        self._write([self._entry(
            sequence, asdict(event), datetime.now(timezone.utc), None, reason, delay_s
        )])

    def miss_unseen(self, sequence: int, image_indexes: list[int], reason: str) -> None:
        """Record triggers known only from the gap they left in the image numbers.

        Written together: one trip to the card for each would hold up live photos.
        """
        self.stats.failed += len(image_indexes)
        self.stats.last_error = reason
        now = datetime.now(timezone.utc)
        self._write([
            self._entry(
                sequence + n,
                {"lat": None, "lon": None, "image_index": index, "source": GAP_SOURCE},
                now, None, reason,
            )
            for n, index in enumerate(image_indexes)
        ])

    def capture(
        self,
        event: TriggerEvent,
        sequence: int | None = None,
        delay_s: float = 0.0,
        start_within_s: float | None = None,
    ) -> Path | None:
        """Take one photo for a trigger. Returns the path, or None on failure.

        ``delay_s`` is how long the trigger has already waited, and
        ``start_within_s`` how much longer it may wait for the camera.
        """
        if sequence is None:
            sequence = self.register()
        name = f"{self.filename_prefix}_{sequence:04d}.jpg"
        path, partial = self.images_dir / name, self.partial_dir / name
        captured_at = datetime.now(timezone.utc)
        asked = time.monotonic()

        try:
            if start_within_s is not None and isinstance(self.camera, GuardedCamera):
                self.camera.capture(partial, start_within_s=start_within_s)
            else:
                self.camera.capture(partial)
            capture_s = time.monotonic() - asked
            # The camera may have been busy with a preview before it began.
            delay_s += max(0.0, getattr(self.camera, "last_start_s", asked) - asked)
            write_geotag(
                partial,
                GeoTag(
                    lat=event.lat,
                    lon=event.lon,
                    altitude_m=event.alt_msl_m,
                    yaw_deg=event.yaw_deg,
                    timestamp=captured_at,
                    relative_alt_m=event.alt_rel_m,
                ),
            )
            _move_to_disk(partial, path)
        except Exception as error:  # noqa: BLE001 — one bad frame must not end a flight
            self.stats.failed += 1
            self.stats.last_error = str(error)
            self._write([self._entry(
                sequence, asdict(event), captured_at, None, str(error), delay_s
            )])
            return None

        self.stats.captured += 1
        self._write([self._entry(
            sequence, asdict(event), captured_at, path, None, delay_s, capture_s
        )])
        return path

    def _entry(
        self,
        sequence: int,
        details: dict,
        captured_at: datetime,
        path: Path | None,
        error: str | None,
        delay_s: float | None = None,
        capture_s: float | None = None,
    ) -> dict:
        return {
            "seq": sequence,
            "time": captured_at.isoformat(),
            "file": path.name if path else None,
            "error": error,
            "flight": self.info.flight,
            "part": self.info.part,
            # From the trigger reaching the Pi until the camera was asked, and how
            # long the camera then took. The shutter opens somewhere in the second.
            "delay_s": None if delay_s is None else round(delay_s, 3),
            "capture_s": None if capture_s is None else round(capture_s, 3),
            **details,
        }

    def _write(self, entries: list[dict]) -> None:
        with self.manifest_path.open("a", encoding="utf-8") as handle:
            handle.write("".join(json.dumps(entry) + "\n" for entry in entries))
            handle.flush()
            os.fsync(handle.fileno())

    def close(self) -> None:
        self.camera.close()


def _move_to_disk(partial: Path, path: Path) -> None:
    """Force a photo onto the card, then give it its real name.

    The battery is often pulled right after landing.
    """
    with partial.open("rb+") as handle:
        os.fsync(handle.fileno())
    os.replace(partial, path)
    if os.name == "posix":  # the folder entry needs syncing too; Windows cannot
        folder = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(folder)
        finally:
            os.close(folder)


class PhotoQueue:
    """Takes photos on its own thread, in order.

    A full-size capture takes around a second. Doing that on the thread reading
    the flight controller would let triggers pile up unread, and every photo would
    be taken later and later while still carrying its trigger's position. Here
    triggers are timed as they arrive, and any the camera cannot reach in time are
    recorded as missed rather than photographed in the wrong place.
    """

    def __init__(self, max_delay_s: float = MAX_TRIGGER_DELAY_S) -> None:
        self.max_delay_s = max_delay_s
        self._queue: queue.Queue = queue.Queue()
        self._thread: threading.Thread | None = None

    def submit(self, session: CaptureSession, event: TriggerEvent) -> None:
        received = time.monotonic()
        sequence = session.register()
        self._put(lambda: self._take(session, event, sequence, received))

    def submit_lost(self, session: CaptureSession, image_indexes: list[int], reason: str) -> None:
        """Record triggers that never reached the Pi."""
        first = session.register(len(image_indexes))
        log.warning("%d camera trigger(s) lost: %s", len(image_indexes), reason)

        self._put(lambda: session.miss_unseen(first, image_indexes, reason))

    def finish(self, session: CaptureSession) -> None:
        """Close a session once its outstanding photos are done."""

        def close() -> None:
            log.info(
                "photo session %s closed: %d photos, %d missed",
                session.directory.name, session.stats.captured, session.stats.failed,
            )
            session.finish()

        self._put(close)

    def flush(self, timeout_s: float) -> bool:
        """Wait for everything queued so far. False if it did not finish in time."""
        done = threading.Event()
        self._put(done.set)
        return done.wait(timeout_s)

    def _take(
        self, session: CaptureSession, event: TriggerEvent, sequence: int, received: float
    ) -> None:
        failed_before = session.stats.failed
        delay = time.monotonic() - received
        if delay > self.max_delay_s:
            session.miss(
                event, f"camera too slow: {delay:.1f} s behind the trigger", sequence, delay
            )
        else:
            session.capture(event, sequence, delay, self.max_delay_s - delay)
        if session.stats.failed > failed_before:
            log.warning("photo %d missed: %s", sequence, session.stats.last_error)

    def _put(self, job) -> None:
        self._queue.put(job)
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="photos", daemon=True)
            self._thread.start()

    def _run(self) -> None:
        while True:
            job = self._queue.get()
            try:
                job()
            except Exception:  # noqa: BLE001 — e.g. a full disk; the next may work
                log.exception("photo handling failed")


class CaptureService:
    """Feeds MAVLink messages to a trigger source and captures on demand."""

    def __init__(self, session: CaptureSession, trigger: TriggerSource) -> None:
        self.session = session
        self.trigger = trigger

    def handle_message(self, msg) -> Path | None:
        """Process one MAVLink message. Returns a path if a photo was taken."""
        event = self.trigger.feed(msg)
        return None if event is None else self.session.capture(event)

    def run(self, link, stop_after_s: float | None = None, on_capture=None) -> CaptureStats:
        """Read from a MAVLink connection until stopped.

        ``link`` is a pymavlink connection. Messages from other systems sharing
        the link are ignored — a second ground station's heartbeat is not the
        aircraft's (see gcs/link/state.py for the bug that taught us this).
        """
        deadline = None if stop_after_s is None else time.monotonic() + stop_after_s

        while deadline is None or time.monotonic() < deadline:
            msg = link.recv_match(blocking=True, timeout=1.0)
            if msg is None:
                continue
            if msg.get_srcSystem() != link.target_system:
                continue

            path = self.handle_message(msg)
            if path is not None and on_capture is not None:
                on_capture(path, self.session.stats)

        return self.session.stats
