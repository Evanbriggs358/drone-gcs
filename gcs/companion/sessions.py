"""What the Pi remembers about each photo session, across restarts.

Every session folder holds a small ``session.json``. It exists so that a service
restarted in mid-air can tell it is still on the same flight, and pick up the
image numbering where the last folder left off.
"""

from __future__ import annotations

import json
import logging
import os
from dataclasses import asdict, dataclass
from pathlib import Path

log = logging.getLogger(__name__)

INFO_FILE = "session.json"
#: Marks a trigger known only from a gap in the autopilot's image numbers.
GAP_SOURCE = "image_number_gap"


@dataclass
class SessionInfo:
    #: Counts up from 1. The Pi's clock cannot be trusted to order flights.
    number: int
    #: Name of the flight's first folder. Folders sharing it are one flight.
    flight: str
    part: int = 1
    #: Started because the aircraft was armed, so an unclosed one was cut short.
    armed: bool = False
    closed: bool = False

    def save(self, directory: Path) -> None:
        """Replace the file in one step, so a power cut cannot leave half of it."""
        temporary = directory / (INFO_FILE + ".tmp")
        with temporary.open("w", encoding="utf-8") as handle:
            json.dump(asdict(self), handle)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, directory / INFO_FILE)


@dataclass
class EarlierParts:
    """The rest of a flight that this process did not record itself."""

    info: SessionInfo
    captured: int = 0
    missed: int = 0
    last_image_index: int | None = None


def load_info(directory: Path) -> SessionInfo | None:
    try:
        return SessionInfo(**json.loads((directory / INFO_FILE).read_text(encoding="utf-8")))
    except (OSError, ValueError, TypeError):
        return None


def all_sessions(root: Path) -> list[tuple[Path, SessionInfo]]:
    """Every session with a record, oldest first."""
    if not root.is_dir():
        return []
    found = [(d, load_info(d)) for d in root.iterdir() if d.is_dir()]
    return sorted(((d, i) for d, i in found if i), key=lambda pair: pair[1].number)


def next_number(root: Path) -> int:
    sessions = all_sessions(root)
    return sessions[-1][1].number + 1 if sessions else 1


class SessionNames:
    """Hands out folder names and flight numbers from memory.

    The card is read once, when the service starts. A flight can begin while the card
    is stalled, and the thread that starts it also listens to the flight controller.
    """

    def __init__(self, root: Path) -> None:
        self.root = root
        self._names = {d.name for d in root.iterdir()} if root.is_dir() else set()
        self._number = next_number(root) - 1

    def new(self, wanted: str) -> tuple[Path, int]:
        """A folder not used before, though not made yet, and the next number.

        A Pi has no battery-backed clock, so without internet it can boot with an old
        time and produce a name it has already used.
        """
        name, attempt = wanted, 1
        while name in self._names:
            attempt += 1
            name = f"{wanted}_{attempt}"
        self._names.add(name)
        self._number += 1
        return self.root / name, self._number


def read_records(manifest: Path) -> tuple[list[dict], int]:
    """Records from a photo log, and how many lines were unreadable.

    A power cut can leave the last line half written. That must not cost the rest.
    """
    records, bad = [], 0
    with manifest.open("rb") as handle:
        for line in handle:
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except ValueError:
                record = None
            if isinstance(record, dict):
                records.append(record)
            else:
                bad += 1
    return records, bad


def find_interrupted(root: Path) -> EarlierParts | None:
    """The newest session, if it belongs to a flight that never finished."""
    sessions = all_sessions(root)
    if not sessions:
        return None
    newest = sessions[-1][1]
    if newest.closed or not newest.armed:
        return None

    earlier = EarlierParts(info=newest)
    for directory, info in sessions:
        if info.flight != newest.flight:
            continue
        try:
            records, _ = read_records(directory / "captures.jsonl")
        except OSError:
            continue  # nothing was triggered before it stopped
        for record in records:
            if record.get("file"):
                earlier.captured += 1
            else:
                earlier.missed += 1
            # Gaps are written after the trigger that revealed them, so are not latest.
            if record.get("image_index") is not None and record.get("source") != GAP_SOURCE:
                earlier.last_image_index = record["image_index"]
    return earlier
