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


# -- the plan that is uploaded -------------------------------------------------

REQUEST = {"polygon": [[1, 2], [3, 4], [5, 6]], "altitude_m": 60, "ground_speed_ms": 7,
           "front_overlap": 0.8, "auto_heading": True, "heading_deg": 0, "keep_inside": True}
PLAN = {"waypoints": [[1, 2], [3, 4]], "stats": {"photo_spacing_m": 9.3}, "request": REQUEST,
        "fence": {"vertices": [[0, 0], [9, 0], [9, 9]], "max_altitude_m": 90}}


def test_the_mission_is_exactly_what_the_plan_was_made_from():
    assert call("missionFrom", PLAN) == {
        "waypoints": PLAN["waypoints"], "home": [1, 2], "altitude_m": 60,
        "ground_speed_ms": 7, "trigger_distance_m": 9.3,
        "boundary": PLAN["fence"]["vertices"], "fence_max_altitude_m": 90,
    }
    assert call("missionFrom", None) is None


def upload_problem(settings, checked="plan", plan=PLAN):
    """Compares by identity, as the page does, so it is built inside the script."""
    script = (
        f"{RULES.read_text(encoding='utf-8')}\nconst plan = {json.dumps(plan)};"
        f"console.log(JSON.stringify(Rules.uploadProblem(plan, {json.dumps(settings)}, {checked})))"
    )
    out = subprocess.run([NODE, "-"], input=script, capture_output=True, text=True,
                         encoding="utf-8", check=True)
    return json.loads(out.stdout)


@pytest.mark.parametrize("change", [
    {"altitude_m": 65}, {"ground_speed_ms": 7.5}, {"front_overlap": 0.75},
    {"keep_inside": False}, {"polygon": [[1, 2], [3, 4], [5, 6.0001]]},
    {"auto_heading": False},
], ids=str)
def test_any_changed_setting_blocks_the_upload(change):
    assert "changed since" in upload_problem({**REQUEST, **change})


def test_only_a_checked_and_current_plan_can_be_uploaded():
    assert upload_problem(REQUEST) is None
    assert upload_problem({**REQUEST, "heading_deg": 35}) is None  # planning set this one
    assert "not been checked" in upload_problem(REQUEST, checked="null")
    assert "not been checked" in upload_problem(REQUEST, checked="{...plan}")
    assert "no up-to-date plan" in upload_problem(REQUEST, plan=None)
    assert "geofence" in upload_problem(REQUEST, plan={**PLAN, "fence": None})


@pytest.mark.parametrize("reply, tone, words", [
    ({"confirmed": True, "current": "LAND"}, "good", "confirmed by the drone"),
    ({"confirmed": False, "current": "AUTO", "detail": "refused"}, "bad", "NOT CONFIRMED: refused"),
    ({}, "bad", "NOT CONFIRMED"),
])
def test_a_flight_button_only_claims_what_the_drone_reported(reply, tone, words):
    message = call("modeMessage", "Land", reply)
    assert message["tone"] == tone and words in message["text"]


@pytest.mark.parametrize("keep_inside", [True, False])
def test_the_fence_on_the_aircraft_is_the_one_on_the_map(monkeypatch, keep_inside):
    """From the page's own planner to what the Pi writes, corner for corner."""
    import importlib
    from contextlib import nullcontext

    from gcs.link import fence as fences

    service = importlib.import_module("gcs.companion.service")
    request = {
        "polygon": [[47.6075, -122.3335], [47.6075, -122.3318], [47.6062, -122.3318],
                    [47.6062, -122.3335]],
        "altitude_m": 40, "front_overlap": 0.7, "side_overlap": 0.6, "auto_heading": True,
        "heading_deg": 0, "pattern": "nadir", "ground_speed_ms": 4, "keep_inside": keep_inside,
    }
    planner = RULES.with_name("planner.js").read_text(encoding="utf-8")
    script = (
        f"{planner}\n{RULES.read_text(encoding='utf-8')}\nconst r = {json.dumps(request)};"
        "const p = Planner.planSurvey(r); p.request = r;"
        "console.log(JSON.stringify([p.fence, Rules.missionFrom(p)]))"
    )
    out = subprocess.run([NODE, "-"], input=script, capture_output=True, text=True,
                         encoding="utf-8", check=True)
    drawn, mission = json.loads(out.stdout)

    written = []
    monkeypatch.setattr(service.worker, "exclusive_link", lambda: nullcontext())
    monkeypatch.setattr(service, "_set_param", lambda link, name, value: True)
    monkeypatch.setattr(fences, "upload_fence", lambda link, fence: written.append(fence))
    monkeypatch.setattr(fences, "download_fence", lambda link: written[0])
    monkeypatch.setattr(fences, "diff_fence", lambda wanted, stored: [])
    service._upload_fence(service.MissionRequest(**mission))
    assert [list(v) for v in written[0].vertices] == drawn["vertices"]
    assert written[0].max_altitude_m == drawn["max_altitude_m"] == 70
