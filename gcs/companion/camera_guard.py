"""Keeps a stuck camera from quietly ending the survey's photos.

A capture that raises is easy to handle. One that never returns is not: nothing
fails, the count just stops. So every call to the camera is given a time limit,
and a camera that exceeds it, or keeps failing, is closed and opened again.

This only ever touches the camera. What the aircraft does about it is for the
pilot to decide.
"""

from __future__ import annotations

import logging
import os
import threading
import time
from collections.abc import Callable
from pathlib import Path

from .camera import Camera, FakeCamera, Photo
from .photo_quality import problems

log = logging.getLogger(__name__)

#: A capture taking longer than this means the camera is stuck.
CAPTURE_TIMEOUT_S = float(os.environ.get("DRONE_CAPTURE_TIMEOUT_S", "5.0"))
#: Failures in a row that also count as stuck, such as a cable working loose.
FAILURES_BEFORE_RESTART = 3
RETRY_EVERY_S = 5.0
#: Opening the camera includes a warm-up, so it is allowed longer than a photo.
OPEN_TIMEOUT_S = 15.0
#: After this many failed attempts the whole service is restarted, because only a
#: new process can take back a camera the stuck one still holds.
ATTEMPTS_BEFORE_GIVING_UP = 2


class CameraNotResponding(RuntimeError):
    """The camera is stuck, or being restarted."""


class CameraBusy(RuntimeError):
    """The camera is taking a photo."""


def check_photo(path: str | Path) -> str | None:
    """Raise if a photo is unusable. Returns a warning if it only looks wrong."""
    from PIL import Image, ImageStat

    try:
        with Image.open(path) as image:
            size = image.size
            image.draft("L", (size[0] // 8, size[1] // 8))  # quicker, still reads it all
            grey = image.convert("L")
    except Exception as error:
        raise RuntimeError(f"the test photo could not be read: {error}") from error
    mean, spread = ImageStat.Stat(grey).mean[0], ImageStat.Stat(grey).stddev[0]
    if mean < 10 or mean > 245 or spread < 3:
        look = "black" if mean < 10 else "white" if mean > 245 else "blank"
        return (f"The test photo is almost completely {look}. Check the lens cap and look "
                "at the camera preview. Indoors it may just be too dark")
    return None


def _describe(found: list[str]) -> str | None:
    """The first problem with the test photo, in words a pilot can act on."""
    return next((TEST_PHOTO_PROBLEMS[kind] for kind in found), None)


TEST_PHOTO_PROBLEMS = {
    "dark": "The test photo is too dark, even at the camera's limits. Indoors that is "
            "normal. Outdoors, check the lens cap or wait for more light",
    "bright": "The test photo is too bright, or has large pure white areas",
    "blurry": "Photos would be blurred at the planned speed in this light. Fly slower "
              "or higher, or wait for more light",
}


class GuardedCamera:
    """Wraps a camera with a time limit and automatic restarts.

    Pass None for ``camera`` to have it opened in the background, so that a missing
    camera cannot stop the rest of the service from starting.
    """

    def __init__(
        self,
        camera: Camera | None,
        reopen: Callable[[], Camera],
        timeout_s: float = CAPTURE_TIMEOUT_S,
        retry_every_s: float = RETRY_EVERY_S,
        open_timeout_s: float = OPEN_TIMEOUT_S,
        give_up: Callable[[], None] | None = None,
    ) -> None:
        self.camera = camera
        self.timeout_s = timeout_s
        self.retry_every_s = retry_every_s
        self.restarts = 0
        #: When the latest photo actually began, after any wait for the camera.
        self.last_start_s = 0.0
        self._reopen = reopen
        self._busy = threading.Lock()
        self._state = threading.Lock()
        self._problem: str | None = None
        self._problem_since = 0.0
        self._failures = 0
        self._open_timeout_s = open_timeout_s
        self._give_up = give_up
        if camera is None:
            self._problem, self._problem_since = "the camera is not open yet", time.monotonic()
            threading.Thread(target=self._recover, name="camera-open", daemon=True).start()

    def status(self) -> dict:
        with self._state:
            return {
                "ok": self._problem is None,
                "problem": self._problem,
                "down_s": round(time.monotonic() - self._problem_since, 1)
                if self._problem else 0.0,
                "restarts": self.restarts,
            }

    def capture(self, start_within_s: float | None = None) -> Photo:
        """Take a photo. Raises CameraBusy if it cannot start within the limit."""
        def take(camera: Camera) -> Photo:
            self.last_start_s = time.monotonic()
            return camera.capture()

        try:
            photo = self._call(
                take, wait_s=self.timeout_s if start_within_s is None else start_within_s
            )
        except (CameraNotResponding, CameraBusy):
            raise
        except Exception as error:
            self._failures += 1
            if self._failures >= FAILURES_BEFORE_RESTART:
                self._restart(f"{self._failures} photos in a row failed: {error}")
            raise
        self._failures = 0
        return photo

    def test_photo(self, folder: Path, plan: dict | None = None) -> tuple[str, str | None]:
        """Take a photo the way a survey does, save it, check it and delete it.

        Returns what was found and any warning. Raises if there is no usable photo.
        """
        # A plain file beside the flight folders, so it proves that storage works
        # and is never mistaken for a flight.
        path = Path(folder) / f"preflight_test_{time.monotonic_ns()}.jpg"
        for old in Path(folder).glob("preflight_test_*.jpg"):
            try:  # left by a photo that finished after its time limit
                if time.time() - old.stat().st_mtime > 60:
                    old.unlink()
            except OSError:
                pass
        try:
            photo = self.capture(start_within_s=1.0)
            with path.open("wb") as handle:
                handle.write(photo.jpeg)
                handle.flush()
                os.fsync(handle.fileno())
            detail = f"Test photo taken and checked ({len(photo.jpeg) / 1024:.0f} KB"
            if photo.exposure_s and photo.gain:
                detail += f", 1/{1 / photo.exposure_s:.0f} s, gain {photo.gain:.1f}"
            warning = check_photo(path) or _describe(problems(photo, plan))
            return detail + ")", warning
        finally:
            path.unlink(missing_ok=True)

    def capture_preview_bytes(self) -> bytes:
        """A preview, only if the camera is free: survey photos come first."""
        return self._call(lambda camera: camera.capture_preview_bytes(), wait_s=0.0)

    def close(self) -> None:
        if self.camera is not None:
            self.camera.close()

    def _call(self, job, wait_s: float):
        self._raise_if_down()
        busy = self._busy
        if not busy.acquire(timeout=max(0.0, wait_s)):
            self._raise_if_down()
            raise CameraBusy("the camera is busy")
        camera, done, result = self.camera, threading.Event(), {}

        def run() -> None:
            try:
                result["value"] = job(camera)
            except Exception as error:  # noqa: BLE001 — raised again by the caller
                result["error"] = error
            finally:
                done.set()

        # A stuck call cannot be interrupted, only abandoned, so it gets a thread
        # of its own. Its lock is abandoned with it; a restart makes a new one.
        threading.Thread(target=run, name="camera", daemon=True).start()
        if not done.wait(self.timeout_s):
            problem = f"the camera did not respond within {self.timeout_s:g} s"
            self._restart(problem)
            raise CameraNotResponding(problem)
        busy.release()
        if "error" in result:
            raise result["error"]
        return result["value"]

    def _raise_if_down(self) -> None:
        with self._state:
            if self._problem is not None:
                raise CameraNotResponding(f"camera restarting: {self._problem}")

    def _restart(self, problem: str) -> None:
        with self._state:
            if self._problem is not None:
                return
            self._problem, self._problem_since = problem, time.monotonic()
        log.error("camera problem: %s. Restarting the camera", problem)
        threading.Thread(target=self._recover, name="camera-restart", daemon=True).start()

    def _recover(self) -> None:
        old = self.camera
        if old is not None:
            closing = threading.Thread(target=_close_quietly, args=(old,), daemon=True)
            closing.start()
            closing.join(self.timeout_s)  # closing a stuck camera can get stuck too

        attempts = 0
        while True:
            try:
                camera = self._open()
                if isinstance(camera, FakeCamera) and old and not isinstance(old, FakeCamera):
                    raise RuntimeError("only a simulated camera was available")
                break
            except Exception as error:  # noqa: BLE001 — keep trying for the whole flight
                attempts += 1
                log.error("could not open the camera: %s", error)
                if old is None:
                    with self._state:
                        self._problem = f"the camera is not open yet: {error}"
                # Only if it worked before: a camera that was never there would
                # otherwise restart the service over and over.
                if old is not None and self._give_up and attempts == ATTEMPTS_BEFORE_GIVING_UP:
                    self._give_up()
                time.sleep(self.retry_every_s)

        with self._state:
            self.camera = camera
            self._busy = threading.Lock()
            self._failures = 0
            self._problem = None
            if old is not None:
                self.restarts += 1
        log.warning("camera %s", "opened" if old is None else "restarted")

    def _open(self) -> Camera:
        """Open the camera, giving up on an attempt that hangs."""
        done, result = threading.Event(), {}

        def run() -> None:
            try:
                result["camera"] = self._reopen()
            except Exception as error:  # noqa: BLE001 — raised again below
                result["error"] = error
            with self._state:
                abandoned = result.get("abandoned")
                done.set()
            if abandoned and "camera" in result:
                _close_quietly(result["camera"])  # or it would block the next attempt

        threading.Thread(target=run, name="camera-open", daemon=True).start()
        done.wait(self._open_timeout_s)
        with self._state:
            if not done.is_set():
                result["abandoned"] = True
                raise CameraNotResponding(
                    f"the camera did not open within {self._open_timeout_s:g} s"
                )
        if "error" in result:
            raise result["error"]
        return result["camera"]


def _close_quietly(camera: Camera) -> None:
    try:
        camera.close()
    except Exception:  # noqa: BLE001 — it is already broken
        pass
