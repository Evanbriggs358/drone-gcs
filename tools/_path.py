"""Lets ``python tools/<script>.py`` find the gcs package.

Python only looks in the script's own folder, which is this one. Importing gcs
here also makes sure MAVLink 2 is selected before any script loads pymavlink.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import gcs  # noqa: E402,F401
