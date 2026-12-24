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
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Protocol

from ..planning.geo import haversine_m
from .camera import Camera
from .geotag import GeoTag, add_geotag
from .camera_guard import GuardedCamera
from .photo_quality import QualityLog, blur_px, problems
from .sessions import GAP_SOURCE, EarlierParts, SessionInfo, SessionNames

log = logging.getLogger(__name__)

#: A photo starting later than this after its trigger is skipped. The aircraft has
#: moved on, so the photo would be tagged with a place it does not show. At 8 m/s
#: one second is 8 m. Provisional: choose the real value from the delays recorded
#: in captures.jsonl once the camera has been timed on the Pi.
MAX_TRIGGER_DELAY_S = float(os.environ.get("DRONE_MAX_TRIGGER_DELAY_S", "1.0"))

#: Memory that photos waiting for the card may use. About 60 photos of 6 MB, or a minute
#: and a half of the card doing nothing, and a small part of the Pi's 8 GB.
PHOTO_MEMORY_MB = float(os.environ.get("DRONE_PHOTO_MEMORY_MB", "400"))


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
    #: Safely on the card, not just taken.
    captured: int = 0
    #: Triggers that produced no photo, for whatever reason.
    failed: int = 0
    #: Counted as they arrive, so a stuck camera shows as triggers with no photos.
    triggers: int = 0
    #: Of the failed ones, photos that were taken but could not be put on the card.
    unsaved: int = 0
    started_at: float = field(default_factory=time.monotonic)
    last_error: str | None = None
    quality: QualityLog = field(default_factory=QualityLog)
    # Photos are taken on one thread and saved on another, and both count here.
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def miss(self, reason: str, count: int = 1, unsaved: bool = False) -> None:
        with self._lock:
            self.failed += count
            self.unsaved += count if unsaved else 0
            self.last_error = reason

    def save(self) -> None:
        with self._lock:
            self.captured += 1

    @property
    def elapsed_s(self) -> float:
        return time.monotonic() - self.started_at

    @property
    def pending(self) -> int:
        return self.triggers - self.captured - self.failed


def _at_once(job: Callable[[], None]) -> None:
    job()


def _rounded(value: float | None, digits: int) -> float | None:
    return None if value is None else round(value, digits)


@dataclass
class TakenPhoto:
    """A photo with its position already inside it, waiting to go on the card."""

    name: str
    jpeg: bytes
    #: Its line for captures.jsonl.
    entry: dict
    taken_s: float


def _new_directory(root: Path, name: str) -> Path:
    """Create a folder that did not exist before, adding a number if needed.

    Photos are numbered from 1 in each session, so reusing a folder would overwrite
    an earlier flight.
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
        names: SessionNames | None = None,
        disk: Callable = _at_once,
    ) -> None:
        self.camera = camera
        stamp = name or datetime.now(timezone.utc).strftime("%Y-%m-%d_%H%M%S")
        folder, number = (names or SessionNames(Path(output_root))).new(stamp)
        self._created = self._info_saved = False
        self._use(folder)
        #: Earlier folders of the same flight, when the service restarted mid-air.
        self.earlier = earlier
        self.info = SessionInfo(
            number=number,
            flight=earlier.info.flight if earlier else self.directory.name,
            part=earlier.info.part + 1 if earlier else 1,
            armed=armed,
        )
        self.filename_prefix = filename_prefix
        self.stats = CaptureStats()
        #: The survey being flown, if there is one. save_plan() keeps it.
        self.plan: dict | None = None
        disk(self._create_early)

    def _use(self, directory: Path) -> None:
        self.directory = directory
        self.images_dir = directory / "images"
        # Photos are finished here, then moved, so images/ never holds half a photo.
        self.partial_dir = directory / "partial"
        self.manifest_path = directory / "captures.jsonl"

    def _create_early(self) -> None:
        """A failure here costs nothing yet: the first photo tries again."""
        try:
            self.create()
        except OSError as error:
            log.warning("could not make %s yet: %s", self.directory.name, error)

    def create(self) -> None:
        """Make the folder. Everything that writes calls this first, so that a card
        which fails once is tried again rather than costing the whole flight."""
        if not self._created:
            self._make_folders()
        if not self._info_saved:
            self.info.save(self.directory)
            self._info_saved = True

    def _make_folders(self) -> None:
        if not self.directory.is_dir() or self.images_dir.exists():
            self._use(_new_directory(self.directory.parent, self.directory.name))
            if self.info.part == 1:
                self.info.flight = self.directory.name
        self.images_dir.mkdir()
        self._created = True

    def mark_armed(self) -> None:
        """This session turned out to be a flight. Call save_info() to keep that."""
        self.info.armed = True

    def save_info(self) -> None:
        self.create()
        self.info.save(self.directory)

    def separate(self) -> None:
        """Undo joining an earlier flight that turned out to be a different one.

        Call save_info() to keep that.
        """
        self.earlier = None
        self.info.flight, self.info.part = self.directory.name, 1

    def finish(self) -> None:
        """Mark the flight as properly ended, so a restart does not continue it."""
        self.create()
        self.info.closed = True  # after its last record: see is_recording
        self.info.save(self.directory)
        try:
            self.partial_dir.rmdir()  # only succeeds when empty
        except OSError:
            pass

    def save_plan(self) -> None:
        """Keep the planned survey with its photos, for the coverage check."""
        self.create()
        with (self.directory / "plan.json").open("w", encoding="utf-8") as handle:
            json.dump(self.plan, handle)
            handle.flush()
            os.fsync(handle.fileno())

    def register(self, count: int = 1) -> int:
        """Count triggers as they arrive. Returns the first one's number."""
        first = self.stats.triggers + 1
        self.stats.triggers += count
        return first

    # Each of these counts at once, and hands anything for the card to ``disk``, which
    # may put it off. A card can stall for seconds, and the next photo must not wait.

    def miss(
        self,
        event: TriggerEvent,
        reason: str,
        sequence: int | None = None,
        delay_s: float | None = None,
        disk: Callable = _at_once,
    ) -> None:
        """Record a trigger that no photo was taken for."""
        if sequence is None:
            sequence = self.register()
        self.stats.miss(reason)
        entry = self._entry(
            sequence, asdict(event), datetime.now(timezone.utc), None, reason, delay_s
        )
        disk(lambda: self._write([entry]))

    def miss_unseen(
        self, sequence: int, image_indexes: list[int], reason: str, disk: Callable = _at_once
    ) -> None:
        """Record triggers known only from the gap they left in the image numbers."""
        self.stats.miss(reason, len(image_indexes))
        now = datetime.now(timezone.utc)
        entries = [
            self._entry(
                sequence + n,
                {"lat": None, "lon": None, "image_index": index, "source": GAP_SOURCE},
                now, None, reason,
            )
            for n, index in enumerate(image_indexes)
        ]
        disk(lambda: self._write(entries))

    def capture(self, event: TriggerEvent) -> Path | None:
        """Take one photo and save it straight away. Returns None on failure."""
        taken = self.take(event)
        return None if taken is None else self.save(taken)

    def take(
        self,
        event: TriggerEvent,
        sequence: int | None = None,
        delay_s: float = 0.0,
        start_within_s: float | None = None,
        disk: Callable = _at_once,
    ) -> TakenPhoto | None:
        """Take one photo for a trigger, keeping it in memory. None on failure.

        ``delay_s`` is how long the trigger has already waited, and
        ``start_within_s`` how much longer it may wait for the camera. The position is
        put into the photo here, so nothing that happens later can mix them up.
        """
        if sequence is None:
            sequence = self.register()
        captured_at = datetime.now(timezone.utc)
        asked = time.monotonic()
        try:
            if start_within_s is not None and isinstance(self.camera, GuardedCamera):
                photo = self.camera.capture(start_within_s=start_within_s)
            else:
                photo = self.camera.capture()
            capture_s = time.monotonic() - asked
            # The camera may have been busy with a preview before it began.
            delay_s += max(0.0, getattr(self.camera, "last_start_s", asked) - asked)
            jpeg = add_geotag(photo.jpeg, GeoTag(
                lat=event.lat,
                lon=event.lon,
                altitude_m=event.alt_msl_m,
                yaw_deg=event.yaw_deg,
                timestamp=captured_at,
                relative_alt_m=event.alt_rel_m,
            ))
        except Exception as error:  # noqa: BLE001 — one bad frame must not end a flight
            self.miss(event, str(error), sequence, delay_s, disk)
            return None

        found, blur = problems(photo, self.plan), blur_px(photo, self.plan)
        self.stats.quality.add(found)
        entry = self._entry(
            sequence, asdict(event), captured_at, None, None, delay_s, capture_s
        )
        entry.update(
            exposure_s=photo.exposure_s,
            gain=_rounded(photo.gain, 2),
            brightness=_rounded(photo.brightness, 1),
            white=_rounded(photo.white, 3),
            blur_px=_rounded(blur, 2),
            problems=found,
        )
        return TakenPhoto(
            f"{self.filename_prefix}_{sequence:04d}.jpg", jpeg, entry, time.monotonic()
        )

    def save(self, taken: TakenPhoto) -> Path | None:
        """Put a photo safely on the card. Returns the path, or None on failure."""
        path = partial = None
        try:
            self.create()
            path, partial = self.images_dir / taken.name, self.partial_dir / taken.name
            self.partial_dir.mkdir(exist_ok=True)
            with partial.open("wb") as handle:
                handle.write(taken.jpeg)
            _move_to_disk(partial, path)
        except Exception as error:  # noqa: BLE001 — e.g. a full card
            self.stats.miss(f"could not be saved: {error}", unsaved=True)
            log.warning("%s could not be saved: %s", taken.name, error)
            taken.entry["error"] = self.stats.last_error
            path = None
            try:
                if partial is not None:
                    partial.unlink(missing_ok=True)
            except OSError:
                pass
        else:
            self.stats.save()
            taken.entry["file"] = path.name
        # From the photo being taken until it was safe, to show how the card copes.
        taken.entry["save_s"] = round(time.monotonic() - taken.taken_s, 3)
        self._write([taken.entry])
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
        self.create()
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


class _Worker:
    """Does jobs one at a time, in order, on a thread of its own."""

    def __init__(self, name: str) -> None:
        self._name = name
        self._queue: queue.Queue = queue.Queue()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._unfinished = 0

    @property
    def idle(self) -> bool:
        """True once nothing is waiting or being done."""
        return self._unfinished == 0

    def put(self, job: Callable[[], None]) -> None:
        with self._lock:
            self._unfinished += 1
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name=self._name, daemon=True)
                self._thread.start()
        self._queue.put(job)

    def _run(self) -> None:
        while True:
            job = self._queue.get()
            try:
                job()
            except Exception:  # noqa: BLE001 — e.g. a full card; the next may work
                log.exception("%s: a job failed", self._name)
            finally:
                del job  # or its photo would stay in memory until the next one
                with self._lock:
                    self._unfinished -= 1


class PhotoSaver:
    """Puts photos on the card in the background, from a limited amount of memory.

    An SD card can stop for several seconds. Photos taken meanwhile wait here. They
    exist nowhere else, so a power cut loses them: see ``waiting``.
    """

    def __init__(self, limit_mb: float = PHOTO_MEMORY_MB) -> None:
        self.limit_bytes = int(limit_mb * 1e6)
        self._disk = _Worker("photo-saver")
        #: Over the whole run, so that a new session cannot hide what was lost.
        self.unsaved = 0
        self.failed_writes = 0
        self.last_error: str | None = None
        self._changed = threading.Condition()
        self._bytes = 0
        self._largest = 0
        self._taken: list[float] = []

    @property
    def idle(self) -> bool:
        return self._disk.idle

    def later(self, job: Callable[[], None]) -> None:
        """Do something with the card, after everything already waiting for it."""

        def run() -> None:
            try:
                job()
            except Exception as error:
                self.failed_writes += 1
                self.last_error = str(error)
                raise

        self._disk.put(run)

    @property
    def waiting(self) -> int:
        """Photos in memory that are not safely on the card yet."""
        return len(self._taken)

    def status(self) -> dict:
        with self._changed:
            return {
                "waiting": len(self._taken),
                "waiting_mb": round(self._bytes / 1e6, 1),
                "limit_mb": round(self.limit_bytes / 1e6),
                "unsaved": self.unsaved,
                "failed_writes": self.failed_writes,
                "last_error": self.last_error,
                "oldest_s": round(time.monotonic() - self._taken[0], 1) if self._taken else 0.0,
            }

    def wait_for_room(self, within_s: float) -> bool:
        """Wait until another photo fits. Asked first, so the limit is never passed."""
        with self._changed:
            return self._changed.wait_for(
                lambda: not self._taken or self._bytes + self._largest <= self.limit_bytes,
                max(0.0, within_s),
            )

    def save(self, session: CaptureSession, taken: TakenPhoto) -> None:
        size = len(taken.jpeg)
        with self._changed:
            self._bytes += size
            self._largest = max(self._largest, size)
            self._taken.append(taken.taken_s)

        def job() -> None:
            try:
                session.save(taken)
            finally:
                if "file" not in taken.entry or taken.entry["file"] is None:
                    self.unsaved += 1
                    self.last_error = session.stats.last_error
                with self._changed:
                    self._bytes -= size
                    self._taken.pop(0)
                    self._changed.notify_all()

        self.later(job)


class PhotoQueue:
    """Takes photos on its own thread, in order, and has them saved on another.

    A full-size capture takes a third of a second. Doing that on the thread reading
    the flight controller would let triggers pile up unread, and every photo would
    be taken later and later while still carrying its trigger's position. Here
    triggers are timed as they arrive, and any the camera cannot reach in time are
    recorded as missed rather than photographed in the wrong place.
    """

    def __init__(
        self, max_delay_s: float = MAX_TRIGGER_DELAY_S, saver: PhotoSaver | None = None
    ) -> None:
        self.max_delay_s = max_delay_s
        self.saver = saver or PhotoSaver()
        self._camera = _Worker("photos")

    @property
    def idle(self) -> bool:
        """True once every trigger so far is dealt with and everything is on the card."""
        # In this order: the camera's jobs hand theirs over before they finish.
        return self._camera.idle and self.saver.idle

    def submit(self, session: CaptureSession, event: TriggerEvent) -> None:
        received = time.monotonic()
        sequence = session.register()
        self._camera.put(lambda: self._take(session, event, sequence, received))

    def submit_lost(self, session: CaptureSession, image_indexes: list[int], reason: str) -> None:
        """Record triggers that never reached the Pi."""
        first = session.register(len(image_indexes))
        log.warning("%d camera trigger(s) lost: %s", len(image_indexes), reason)
        self._camera.put(
            lambda: session.miss_unseen(first, image_indexes, reason, self.saver.later)
        )

    def finish(self, session: CaptureSession) -> None:
        """Close a session once its outstanding photos are done."""

        def close() -> None:
            log.info(
                "photo session %s closed: %d photos, %d missed",
                session.directory.name, session.stats.captured, session.stats.failed,
            )
            session.finish()

        self._camera.put(lambda: self.saver.later(close))

    def flush(self, timeout_s: float) -> bool:
        """Wait for everything queued so far, on the card. False if out of time."""
        done = threading.Event()
        self._camera.put(lambda: self.saver.later(done.set))
        return done.wait(timeout_s)

    def _take(
        self, session: CaptureSession, event: TriggerEvent, sequence: int, received: float
    ) -> None:
        room = self.saver.wait_for_room(received + self.max_delay_s - time.monotonic())
        delay = time.monotonic() - received
        taken = None
        if not room:
            session.miss(
                event,
                f"no memory left: the SD card is not keeping up, with {self.saver.waiting} "
                "photos waiting",
                sequence, delay, self.saver.later,
            )
        elif delay > self.max_delay_s:
            session.miss(
                event, f"camera too slow: {delay:.1f} s behind the trigger",
                sequence, delay, self.saver.later,
            )
        else:
            taken = session.take(
                event, sequence, delay, self.max_delay_s - delay, self.saver.later
            )
        if taken is None:
            log.warning("photo %d missed: %s", sequence, session.stats.last_error)
        else:
            self.saver.save(session, taken)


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
