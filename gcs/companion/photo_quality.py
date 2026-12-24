"""Decides whether a photo is too dark, too bright or too blurred to map with."""

from __future__ import annotations

from ..planning.camera import PI_CAMERA_MODULE_3, PI_CAMERA_MODULE_3_WIDE
from .camera import Photo

#: Average brightness, 0 to 255. Automatic exposure aims for roughly 100 to 120, so
#: these mean it ran out of room rather than that the ground is dark or pale.
TOO_DARK = 55
TOO_BRIGHT = 200
#: Share of the picture that is pure white. Nothing can be matched there.
TOO_MUCH_WHITE = 0.10
#: Smear from the aircraft moving while the shutter is open.
TOO_BLURRED_PX = 1.0

LENSES = {"standard": PI_CAMERA_MODULE_3, "wide": PI_CAMERA_MODULE_3_WIDE}

#: Warn once this many of the last RECENT photos have the same problem.
RECENT = 10
RECENT_BAD = 3


def blur_px(photo: Photo, plan: dict | None) -> float | None:
    """Expected smear at the speed and height that were planned. None if unknown.

    Works from the shutter time alone, so it does not see vibration or bad focus.
    """
    if photo.exposure_s is None or not plan:
        return None
    speed, height = plan.get("ground_speed_ms"), plan.get("altitude_m")
    if not speed or not height or height <= 0:
        return None
    return LENSES[photo.lens].motion_blur_px(height, speed, photo.exposure_s)


def problems(photo: Photo, plan: dict | None) -> list[str]:
    """Any of "dark", "bright" and "blurry"."""
    found = []
    if photo.brightness is not None:
        if photo.brightness < TOO_DARK:
            found.append("dark")
        elif photo.brightness > TOO_BRIGHT or (photo.white or 0.0) > TOO_MUCH_WHITE:
            found.append("bright")
    blur = blur_px(photo, plan)
    if blur is not None and blur > TOO_BLURRED_PX:
        found.append("blurry")
    return found


class QualityLog:
    """Counts problems over a flight, so that one odd photo does not raise a warning."""

    def __init__(self) -> None:
        self.checked = 0
        self.totals: dict[str, int] = {}
        self._recent: tuple[tuple[str, ...], ...] = ()

    def add(self, found: list[str]) -> None:
        self.checked += 1
        for kind in found:
            self.totals[kind] = self.totals.get(kind, 0) + 1
        self._recent = (*self._recent, tuple(found))[-RECENT:]

    def warnings(self) -> list[dict]:
        """What is worth telling the pilot, now or after landing."""
        recent, result = self._recent, []
        for kind, total in list(self.totals.items()):
            lately = sum(kind in found for found in recent)
            if lately >= RECENT_BAD or total >= max(RECENT_BAD, self.checked / 10):
                result.append({"kind": kind, "recent": lately, "recent_of": len(recent),
                               "total": total, "checked": self.checked})
        return result
