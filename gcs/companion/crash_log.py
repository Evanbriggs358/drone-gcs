"""Write down where the program was if it crashes outright.

A crash inside Python itself leaves no ordinary error message, and the Pi's system log
is kept in memory, so it is gone after a restart. This is a small file on the card.
"""

from __future__ import annotations

import faulthandler
import logging
import os
import platform
from datetime import datetime
from pathlib import Path

log = logging.getLogger(__name__)
_file = None  # kept open: it must still be there at the moment of a crash


def start(path: Path | None = None) -> Path | None:
    """Never stops the service from starting, whatever is wrong with the card."""
    global _file
    path = path or Path(os.environ.get(
        "DRONE_CRASH_LOG", Path.home() / "crash-logs" / "companion.txt"))
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        file = path.open("a", encoding="utf-8")
        file.write(f"--- started {datetime.now().astimezone():%Y-%m-%d %H:%M:%S %z}, "
                   f"Python {platform.python_version()}, process {os.getpid()}\n")
        file.flush()
        faulthandler.enable(file, all_threads=True)
    except OSError as error:
        log.warning("no crash log: %s", error)
        faulthandler.enable()
        return None
    _file, old = file, _file
    if old is not None:
        old.close()
    return path
