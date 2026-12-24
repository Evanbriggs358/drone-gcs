"""Camera abstraction for the companion computer.

The real camera is a Pi Camera Module 3 driven by picamera2, which only exists
on a Raspberry Pi. Everything above this module works against the :class:`Camera`
protocol, so the whole capture pipeline can be developed and tested on a laptop
against :class:`FakeCamera`, then swapped for real hardware unchanged.
"""

from __future__ import annotations

import io
import time
from dataclasses import dataclass
from typing import Protocol, runtime_checkable


@dataclass(frozen=True)
class Photo:
    """A full-size JPEG, still in memory, and how it was taken."""

    jpeg: bytes
    exposure_s: float | None = None
    gain: float | None = None
    #: Average brightness, 0 (black) to 255 (white).
    brightness: float | None = None
    #: Share of the picture that is pure white, 0 to 1.
    white: float | None = None
    lens: str = "standard"


@runtime_checkable
class Camera(Protocol):
    """Anything that can take a photo when asked."""

    def capture(self) -> Photo:
        """Take a full-resolution photo. It touches no disk: see PhotoSaver."""

    def capture_preview_bytes(self) -> bytes:
        """Return a low-resolution JPEG preview as bytes."""
        ...

    def close(self) -> None:
        """Release the device."""


class FakeCamera:
    """Makes synthetic JPEGs. For development and simulator testing.

    Frames carry a visible sequence number so a run can be checked by eye, and
    enough random texture that they compress to a realistic size rather than a
    few hundred bytes of flat colour.
    """

    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        capture_delay_s: float = 0.0,
        fail_every: int | None = None,
    ) -> None:
        self.width = width
        self.height = height
        self.capture_delay_s = capture_delay_s
        #: Fail every Nth capture, to exercise error handling.
        self.fail_every = fail_every
        self.captures = 0
        self.closed = False
        self.exposure_s = 1 / 2000
        self.brightness = 110.0

    def capture(self) -> Photo:
        from PIL import Image, ImageDraw

        self.captures += 1
        if self.fail_every and self.captures % self.fail_every == 0:
            raise RuntimeError(f"simulated camera failure on capture {self.captures}")

        if self.capture_delay_s:
            time.sleep(self.capture_delay_s)

        image = Image.new("RGB", (self.width, self.height), (60, 70, 85))
        draw = ImageDraw.Draw(image)
        # Cheap deterministic texture so JPEG has something to compress.
        for i in range(0, self.width, 17):
            shade = (i * 7) % 200 + 30
            draw.line([(i, 0), (i + 40, self.height)], fill=(shade, shade // 2, 90))
        draw.text((10, 10), f"frame {self.captures}", fill=(255, 255, 255))

        stream = io.BytesIO()
        image.save(stream, "JPEG", quality=90)
        return Photo(stream.getvalue(), self.exposure_s, 1.0, self.brightness, 0.0)

    def capture_preview_bytes(self) -> bytes:
        from PIL import Image, ImageDraw

        image = Image.new("RGB", (320, 240), (60, 70, 85))
        draw = ImageDraw.Draw(image)
        for i in range(0, 320, 17):
            shade = (i * 7) % 200 + 30
            draw.line([(i, 0), (i + 20, 240)], fill=(shade, shade // 2, 90))
        draw.text((10, 10), f"preview {self.captures}", fill=(255, 255, 255))
        buf = io.BytesIO()
        image.save(buf, "JPEG", quality=70)
        return buf.getvalue()

    def close(self) -> None:
        self.closed = True


#: Slowest shutter allowed. At 40 m and 5 m/s it smears the ground by 0.4 pixels.
SLOWEST_SHUTTER_US = 1000
#: Brightness boost allowed, out of the sensor's 16. With the slowest shutter this copes
#: down to about 2,000 lux, a heavily clouded day. More would only turn darkness into
#: grain, which hides the ground texture that matching photos depends on.
HIGHEST_GAIN = 8.0
#: How automatic exposure moves from bright light to dim. In sun the gain stays at 1 and
#: only the shutter changes, down to 1/10000 s. Below 1/2000 s both give way together,
#: and after 1/1000 s only the gain does.
EXPOSURE_STEPS = {
    "shutter": [100, 500, SLOWEST_SHUTTER_US, SLOWEST_SHUTTER_US],
    "gain": [1.0, 1.0, 2.0, HIGHEST_GAIN],
}


def limit_exposure(tuning: dict) -> dict:
    """Put our limits into the camera's tuning. There is no ordinary setting for them."""
    changed = 0
    for algorithm in tuning["algorithms"]:
        if "rpi.agc" in algorithm:
            agc = algorithm["rpi.agc"]
            for channel in agc.get("channels", [agc]):
                channel["exposure_modes"]["normal"] = {
                    key: list(steps) for key, steps in EXPOSURE_STEPS.items()
                }
                changed += 1
    if not changed:
        raise RuntimeError("this camera's tuning has no exposure settings to limit")
    return tuning


class PiCameraModule3:
    """Pi Camera Module 3 via picamera2.

    Configuration carried over from the previous capture daemon, which had these
    right:

    - **Two streams.** Full resolution to disk, a small one for the downlink.
      Sending 12 MP frames over the WiFi link would saturate it.
    - **Focus locked to infinity.** Autofocus hunting mid-survey produces a few
      unusable frames and there is nothing near the camera to focus on anyway.
    - **Fast shutter.** At mapping speeds the exposure time, not the lens, sets
      sharpness. See ``Camera.motion_blur_px`` in gcs/planning/camera.py for the
      arithmetic. Exposure is automatic, within ``EXPOSURE_STEPS``.
    """

    #: Full sensor resolution of the IMX708.
    FULL_RESOLUTION = (4608, 2592)
    #: Small stream for streaming to the ground station.
    PREVIEW_RESOLUTION = (1280, 720)

    def __init__(
        self,
        jpeg_quality: int = 95,
        warmup_s: float = 2.0,
    ) -> None:
        self._camera, model = self._open()
        #: "standard" or "wide". They see different amounts of ground.
        self.lens = "wide" if "wide" in model else "standard"
        config = self._camera.create_still_configuration(
            main={"size": self.FULL_RESOLUTION},
            lores={"size": self.PREVIEW_RESOLUTION},
            display=None,
        )
        self._camera.configure(config)
        self._camera.options["quality"] = jpeg_quality

        self._camera.set_controls({
            "AfMode": 0,          # manual focus
            "LensPosition": 0.0,  # 0 dioptres = infinity
            "AeEnable": True,
            "AeExposureMode": 0,  # "normal", the one limited above
        })

        self._camera.start()
        # Automatic exposure needs a moment before the first frame is right.
        time.sleep(warmup_s)
        try:
            self._check_limits(self._camera.capture_metadata())
        except Exception:
            self.close()  # or it could not be opened again
            raise

    @staticmethod
    def _open(model: str = "imx708"):
        """Open the camera with our exposure limits, which depend on the lens fitted.

        The limits must be supplied before anything at all is asked of the camera:
        picamera2 reads them once, the first time it looks for cameras, and silently
        ignores them afterwards. So this supposes a lens, and starts again if wrong.
        """
        from picamera2 import Picamera2  # only present on a Raspberry Pi

        for _ in range(2):
            tuning = limit_exposure(Picamera2.load_tuning_file(f"{model}.json"))
            try:
                camera = Picamera2(tuning=tuning)
            except IndexError:
                raise RuntimeError(
                    "no camera found. Check its ribbon cable with the power off"
                ) from None
            found = camera.camera_properties["Model"]
            if found == model:
                return camera, model
            camera.close()
            model = found
        raise RuntimeError(f"the camera would not settle on its settings ({model})")

    @staticmethod
    def _check_limits(details: dict) -> None:
        """Refuse to go on with limits that were ignored: photos would be blurred."""
        shutter, gain = details["ExposureTime"], details["AnalogueGain"]
        if shutter > SLOWEST_SHUTTER_US * 1.05 or gain > HIGHEST_GAIN * 1.05:
            raise RuntimeError(
                f"the camera ignored the exposure limits (1/{1e6 / shutter:.0f} s, "
                f"gain {gain:.1f})"
            )

    def capture(self) -> Photo:
        # One request, so the settings and brightness belong to this very picture.
        request = self._camera.capture_request()
        try:
            stream = io.BytesIO()
            request.save("main", stream, format="jpeg")
            details = request.get_metadata()
            width, height = self.PREVIEW_RESOLUTION
            # The small stream starts with one plain brightness value for each pixel.
            grey = request.make_array("lores")[:height, :width]
            brightness, white = float(grey.mean()), float((grey >= 250).mean())
        finally:
            request.release()
        exposure_us = details.get("ExposureTime")
        return Photo(
            stream.getvalue(),
            None if exposure_us is None else exposure_us / 1e6,
            details.get("AnalogueGain"),
            brightness,
            white,
            self.lens,
        )

    def capture_preview_bytes(self) -> bytes:
        stream = io.BytesIO()
        self._camera.capture_file(stream, name="lores", format="jpeg")
        return stream.getvalue()

    def close(self) -> None:
        # After a capture has hung, stop() would wait behind it forever. This
        # clears the queue; picamera2 provides it for a dislodged camera cable.
        cancel = getattr(self._camera, "cancel_all_and_flush", None)
        try:
            if cancel is not None:
                cancel()
            self._camera.stop()
        finally:
            self._camera.close()


def open_camera(fake: bool = False, **kwargs) -> Camera:
    """Open the real camera, or a fake one when off-hardware.

    Falls back to :class:`FakeCamera` with a clear message if picamera2 is not
    installed, so running the service on a laptop is a warning rather than a
    crash.
    """
    if fake:
        return FakeCamera(**kwargs)
    try:
        return PiCameraModule3(**kwargs)
    except ImportError:
        print("picamera2 not available — using FakeCamera. Not for real flights.")
        return FakeCamera()
