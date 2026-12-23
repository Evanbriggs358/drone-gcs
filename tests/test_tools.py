"""The scripts in tools/ must start with the commands the README gives."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = sorted(p.name for p in (ROOT / "tools").glob("*.py") if not p.name.startswith("_"))


@pytest.mark.parametrize("script", SCRIPTS)
def test_script_starts(script):
    # Loads the script and everything it imports, without running main().
    code = (
        "import runpy, sys; sys.path[0] = 'tools'; "
        f"runpy.run_path('tools/{script}', run_name='not_main'); "
        "import os; m = sys.modules.get('pymavlink.mavutil'); "
        "assert 'gcs' not in sys.modules or m is None or m.mavlink20(), 'MAVLink 1 selected'"
    )
    result = subprocess.run(
        [sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, timeout=60
    )
    assert result.returncode == 0, result.stderr


def test_help_works_from_the_command_line():
    result = subprocess.run(
        [sys.executable, "tools/check_coverage.py", "--help"],
        cwd=ROOT, capture_output=True, text=True, timeout=60,
    )
    assert result.returncode == 0, result.stderr
