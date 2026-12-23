"""The page's own decisions, run from the real JavaScript file with Node."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

RULES = Path(__file__).parent.parent / "gcs" / "server" / "static" / "rules.js"
NODE = shutil.which("node")

pytestmark = pytest.mark.skipif(NODE is None, reason="needs Node to run the page's code")


def call(name, *args):
    script = f"{RULES.read_text(encoding='utf-8')}\n" \
             f"console.log(JSON.stringify(Rules.{name}(...{json.dumps(args)})))"
    out = subprocess.run([NODE, "-"], input=script, capture_output=True, text=True,
                         encoding="utf-8", check=True)
    return json.loads(out.stdout)


def test_a_real_aircraft_has_no_banner():
    assert call("aircraftBanner", {"aircraft": "real", "camera_is_fake": False}) is None


def test_a_simulator_says_so():
    assert "NOT A REAL AIRCRAFT" in call("aircraftBanner", {"aircraft": "simulator"})["title"]


@pytest.mark.parametrize("data", [
    {"aircraft": "unknown"}, {}, {"simulated": False},
    {"aircraft": "unknown", "camera_is_fake": True, "simulated": True},
], ids=str)
def test_no_clear_answer_warns_that_it_is_unknown(data):
    banner = call("aircraftBanner", data)
    assert banner["title"].startswith("UNKNOWN") and "Treat it as real" in banner["text"]


def test_a_simulated_camera_does_not_make_a_real_aircraft_simulated():
    banner = call("aircraftBanner", {"aircraft": "real", "camera_is_fake": True})
    assert banner["title"] == "SIMULATED CAMERA." and "aircraft is real" in banner["text"]
