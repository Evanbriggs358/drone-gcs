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
        "fence": {"vertices": [[0, 0], [9, 0], [9, 9]], "max_altitude_m": 90,
                  "encloses_flight": True}}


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


@pytest.mark.parametrize("change, why", [
    ({"fence": {**PLAN["fence"], "encloses_flight": False}}, "does not fit"),
    ({"waypoints": []}, "too small"),
])
def test_a_plan_that_does_not_fit_cannot_be_uploaded(change, why):
    plan = {**PLAN, **change}
    script = f"{RULES.read_text(encoding='utf-8')}\nconst p = {json.dumps(plan)};" \
             "console.log(Rules.uploadProblem(p, p.request, p))"
    out = subprocess.run([NODE, "-"], input=script, capture_output=True, text=True, check=True)
    assert why in out.stdout


def test_the_page_plans_exactly_like_the_tested_planner():
    """Same lines, same verdict, and a fence that is the drawing itself."""
    from gcs.planning import PI_CAMERA_MODULE_3, Pattern, SurveyParams, plan_survey
    from gcs.planning.geo import haversine_m

    shapes = [
        [[47.6075, -122.3335], [47.6078, -122.3318], [47.6062, -122.3320], [47.6064, -122.3337]],
        [[47.6062, -122.3335], [47.6062, -122.3310], [47.6070, -122.3310], [47.6070, -122.3322],
         [47.6080, -122.3322], [47.6080, -122.3335]],
        [[47.6062, -122.3335], [47.6063, -122.3318], [47.6074, -122.3330]],
        [[47.60620, -122.33350], [47.60620, -122.33340], [47.60626, -122.33340]],
    ]
    requests = [
        {"polygon": shape, "altitude_m": 40, "front_overlap": 0.7, "side_overlap": 0.6,
         "auto_heading": auto, "heading_deg": 20, "pattern": pattern, "ground_speed_ms": 5,
         "keep_inside": keep, "all_up_weight_kg": 1.6, "wind_speed_ms": 0}
        for shape in shapes for auto in (True, False) for keep in (True, False)
        for pattern in ("nadir", "crosshatch")
    ]
    planner = RULES.with_name("planner.js").read_text(encoding="utf-8")
    script = f"{planner}\nconsole.log(JSON.stringify({json.dumps(requests)}.map(Planner.planSurvey)))"
    out = subprocess.run([NODE, "-"], input=script, capture_output=True, text=True,
                         encoding="utf-8", check=True)
    for request, page in zip(requests, json.loads(out.stdout), strict=True):
        plan = plan_survey(request["polygon"], PI_CAMERA_MODULE_3, SurveyParams(
            altitude_m=40, front_overlap=0.7, side_overlap=0.6, ground_speed_ms=5, heading_deg=20,
            auto_heading=request["auto_heading"], keep_inside=request["keep_inside"],
            pattern=Pattern(request["pattern"])))
        assert len(page["waypoints"]) == len(plan.waypoints)
        assert all(haversine_m((w.lat, w.lon), p) < 0.05
                   for w, p in zip(plan.waypoints, page["waypoints"]))
        assert page["fence"]["encloses_flight"] is plan.clear_of_edge
        assert page["fence"]["vertices"] == request["polygon"]


# -- the throttle, and old pre-flight results ----------------------------------


@pytest.mark.parametrize("change, words", [
    ({}, "will sink once you switch to Loiter"),
    ({"throttle": "high"}, "will climb"),
    ({"mode": "BRAKE"}, "will sink once you switch to Loiter"),
    ({"mode": "BRAKE", "throttle": "unknown"}, "Cannot tell"),
    ({"mode": "BRAKE", "throttle": "centred"}, None),
    ({"mode": "LOITER"}, "the drone will sink"),
    ({"throttle": "unknown"}, "Cannot tell"),
    ({"throttle": None}, "Cannot tell"),
    ({"throttle": "centred"}, None),
    ({"armed": False}, None),
    ({"airborne": False}, None),  # the stick has to be down to launch
    ({"mode": "RTL"}, "will sink once you switch to Loiter"),
    ({"mode": "RTL", "throttle": "unknown"}, "Cannot tell"),
    ({"mode": "LAND"}, None),
    ({"mode": "STABILIZE"}, None),
], ids=str)
def test_the_throttle_warning(change, words):
    said = call("throttleWarning", {
        "armed": True, "airborne": True, "mode": "AUTO", "throttle": "low", **change})
    assert said is None if words is None else words in said


TAKE_OVER = "centre the throttle, then move the mode switch to Loiter"


def test_while_paused_the_page_says_how_to_take_over():
    paused = {"armed": True, "mode": "BRAKE"}
    assert TAKE_OVER in call("pausedMessage", paused)
    for change in ({"mode": "LOITER"}, {"mode": "AUTO"}, {"armed": False}):
        assert call("pausedMessage", {**paused, **change}) is None
    checklist = (RULES.parents[3] / "FIELD_CHECKLIST.md").read_text(encoding="utf-8")
    assert TAKE_OVER in " ".join(checklist.split())


def test_a_failed_pause_sends_the_pilot_to_the_transmitter():
    refused = call("modeMessage", "Pause", {
        "confirmed": False, "current": "AUTO", "detail": "the flight controller refused"})
    unsent = call("modeFailed", "Pause", "no answer from the Pi")
    for said in (refused, unsent):
        assert said["tone"] == "bad" and "Pause FAILED" in said["text"]
        assert "Use your RC transmitter now" in said["text"] and TAKE_OVER in said["text"]
        # AltHold still holds height without GPS. In Stabilize the pilot has to.
        assert said["text"].index("AltHold") < said["text"].index("Stabilize")
    assert "refused" in refused["text"] and "last reported AUTO" in refused["text"]


def saving(state, waiting=0, mb=0, **more):
    return {"waiting": waiting, "waiting_mb": mb, "limit_mb": 400, **more,
            "power_off": {"state": state, "detail": "why"}}


FLOWN = {"captured": 85}


@pytest.mark.parametrize("state", ["saving", "armed", "recording", "unknown", "new state"])
def test_safe_to_power_off_is_only_said_when_the_pi_says_it(state):
    for waiting in (0, 3):
        said = call("savingMessage", saving(state, waiting), FLOWN)
        assert said is None or "afe to power off" not in said["text"]
    assert call("savingMessage", saving("safe"), FLOWN)["text"].startswith("Safe to power off.")


@pytest.mark.parametrize("nothing", [None, {}, {"waiting": 0}])
def test_an_older_pi_service_never_looks_safe(nothing):
    assert call("savingMessage", nothing, FLOWN) is None


def test_waiting_photos_are_counted():
    assert "1 photo waiting" in call("savingMessage", saving("saving", 1), FLOWN)["text"]
    assert "10 photos waiting" in call("savingMessage", saving("saving", 10), FLOWN)["text"]


@pytest.mark.parametrize("waiting, warned", [(1, False), (10, False), (11, True), (60, True)])
def test_more_than_ten_waiting_photos_tells_the_pilot_to_return(waiting, warned):
    flying = {"armed": True, "mode": "AUTO"}
    said = call("savingMessage", saving("saving", waiting), FLOWN, flying)
    assert ("CAN'T KEEP UP" in said["text"] and "Press Return" in said["text"]) is warned
    assert (said["tone"] == "bad") is warned
    assert f"{waiting} photo" in said["text"]


@pytest.mark.parametrize("vehicle", [
    {"armed": True, "mode": "RTL"}, {"armed": True, "mode": "LAND"},
    {"armed": False, "mode": "LAND"}, None,
])
def test_return_is_not_suggested_when_it_makes_no_sense(vehicle):
    said = call("savingMessage", saving("saving", 11), FLOWN, vehicle)["text"]
    assert "CAN'T KEEP UP" in said and "ot power off" in said and "Press Return" not in said


def test_photos_that_could_not_be_saved_are_never_hidden():
    lost = {"unsaved": 5, "last_error": "card full"}
    for state, waiting, warned in (
        ("safe", 0, False), ("armed", 0, False), ("recording", 0, False),
        ("saving", 1, True), ("saving", 0, True), ("unknown", 0, True),
    ):
        said = call("savingMessage", saving(state, waiting, **lost), FLOWN)
        assert "5 photos could NOT be saved: card full" in said["text"] and said["tone"] == "bad"
        assert ("ot power off" in said["text"].replace("NOT POWER OFF", "not power off")) is warned
        assert "Every photo is saved" not in said["text"]


def test_missing_photo_records_are_reported():
    said = call("savingMessage", saving("safe", failed_writes=1, last_error="card"), FLOWN)
    assert "INCOMPLETE" in said["text"] and said["tone"] == "bad"


PAGE = """
const nodes = {}, replies = [], ticks = [], asked = [], toasts = [];
const node = () => new Proxy({ textContent: "", innerHTML: "", className: "", value: "", dataset: {},
  classList: { add() {}, remove() {}, toggle() {}, contains: () => false }, style: {},
  handlers: {}, addEventListener(kind, does) { this.handlers[kind] = does; },
  querySelector: () => node(), querySelectorAll: () => [], appendChild() {} },
  { get: (o, k) => k in o ? o[k] : () => node() });
globalThis.document = { getElementById: (id) => nodes[id] = nodes[id] || node(),
  querySelector: () => node(), querySelectorAll: () => [], createElement: () => node(),
  addEventListener() {} };
globalThis.window = globalThis; globalThis.addEventListener = () => {};
globalThis.localStorage = { getItem: () => null, setItem() {} };
globalThis.toast = (text) => { toasts.push(text); };
globalThis.setInterval = (does) => { ticks.push(does); return 1; };
globalThis.clearInterval = () => { ticks.length = 0; };
const anything = new Proxy(function () {}, { set: () => true, apply: () => anything,
  get: (_, k) => k === Symbol.toPrimitive ? () => "" : k === "then" ? undefined : anything });
globalThis.planner = globalThis.L = anything;
const health = { camera: "c", free_disk_gb: 1, link: { connected: true }, aircraft: "real" };
globalThis.fetch = (url) => (asked.push(url), url) !== "api/companion/status"
  ? Promise.resolve({ ok: true, json: async () => ({ url: "u", health }) })
  : new Promise((yes) => replies.push((data) => yes({ ok: true, json: async () => data })));
const settle = () => new Promise((r) => setTimeout(r, 5));
const good = { connected: true, link: { connected: true }, camera: { ok: true }, last_session: {},
  vehicle: { mode: "LAND", armed: false, satellites: 9, gps_fix: "FIX", messages: [] },
  saving: { waiting: 0, waiting_mb: 0, limit_mb: 400, power_off: { state: "safe", detail: "" } } };
"""


def page(steps):
    """Run the real fly.js with a stand-in browser."""
    script = "\n".join([
        RULES.read_text(encoding="utf-8"), PAGE,
        RULES.with_name("fly.js").read_text(encoding="utf-8"),
        "(async () => {", steps, "})();",
    ])
    out = subprocess.run([NODE, "-"], input=script, capture_output=True, text=True,
                         encoding="utf-8")
    assert out.returncode == 0, out.stderr[-1500:]
    return json.loads(out.stdout.strip().splitlines()[-1])


CONNECT = """
  nodes["btn-connect"].handlers.click(); await settle();
"""


def test_a_late_answer_after_disconnecting_never_says_safe():
    said = page(CONNECT + """
  replies.shift()(good); await settle();
  const before = nodes["saving-banner"].textContent;
  ticks.at(-1)(); await settle();   // a request goes out...
  nodes["btn-disconnect"].handlers.click(); await settle();
  while (replies.length) replies.shift()(good);  // ...and is answered too late
  await settle();
  console.log(JSON.stringify([before, nodes["saving-banner"].textContent]));
  process.exit(0);
""")
    assert said[0].startswith("Safe to power off") and said[1] == ""


def test_the_page_warns_but_never_changes_the_mode_itself():
    texts, toasts, asked = page(CONNECT + """
  const texts = [];
  for (const waiting of [10, 11, 12, 3]) {
    if (!replies.length) { ticks.at(-1)(); await settle(); }
    replies.shift()({ ...good, vehicle: { ...good.vehicle, armed: true, mode: "AUTO" },
      saving: { ...good.saving, waiting, power_off: { state: "saving", detail: "" } } });
    await settle();
    texts.push(nodes["saving-banner"].textContent + nodes["saving-banner"].className);
  }
  console.log(JSON.stringify([texts, toasts, asked]));
  process.exit(0);
""")
    assert [("CAN'T KEEP UP" in t and "bad" in t) for t in texts] == [False, True, True, False]
    assert sum("CAN'T KEEP UP" in t for t in toasts) == 1  # once, not every 2 s
    assert set(asked) <= {"api/companion/connect", "api/companion/status", "api/companion/preview"}


def test_a_laptop_that_slept_does_not_show_an_old_safe():
    said = page(CONNECT + """
  const banner = () => nodes["saving-banner"].textContent, real = Date.now;
  replies.shift()(good); await settle();
  const said = [banner()];
  Date.now = () => real() + 3600e3;
  ticks.at(-1)(); said.push(banner());           // woken: nothing has been answered yet
  Date.now = () => real() + 7200e3;
  replies.shift()(good); await settle(); said.push(banner());  // an answer from before a sleep
  ticks.at(-1)(); await settle(); replies.shift()(good); await settle(); said.push(banner());
  console.log(JSON.stringify(said));
  process.exit(0);
""")
    assert said[1] == said[2] == ""
    assert said[0] == said[3] and said[0].startswith("Safe to power off")


def test_connecting_again_clears_an_old_safe():
    said = page(CONNECT + """
  replies.shift()(good); await settle();
  const said = [nodes["saving-banner"].textContent];
  nodes["btn-connect"].handlers.click(); await settle();
  said.push(nodes["saving-banner"].textContent);
  console.log(JSON.stringify(said));
  process.exit(0);
""")
    assert said[0].startswith("Safe to power off") and said[1] == ""


def test_a_lost_link_clears_the_saving_message():
    said = page(CONNECT + """
  replies.shift()(good); await settle();
  const before = nodes["saving-banner"].textContent;
  ticks.at(-1)(); await settle(); replies.shift()({ connected: false }); await settle();
  console.log(JSON.stringify([before, nodes["saving-banner"].textContent]));
  process.exit(0);
""")
    assert said[0].startswith("Safe to power off") and said[1] == ""


def test_bad_photos_are_described():
    assert call("photoWarning", {"quality": []}) is None and call("photoWarning", None) is None
    said = call("photoWarning", {"quality": [
        {"kind": "blurry", "recent": 4, "recent_of": 10, "total": 9, "checked": 30}]})
    assert "BLURRED" in said and "4 of the last 10" in said and "9 of 30" in said


def test_the_pause_button_asks_for_brake():
    assert 'sendMode("BRAKE", "Pause")' in RULES.with_name("fly.js").read_text(encoding="utf-8")


@pytest.mark.parametrize("age_s, silent_s, armed, words", [
    (5, 1, False, None), (119, 1, False, None), (121, 1, False, "2 minutes"),
    (30, 13, False, "not been heard"), (5, 60, False, None), (5, 1, True, "armed"),
])
def test_an_old_ready_to_arm_is_taken_away(age_s, silent_s, armed, words):
    now = 1_000_000
    said = call("readinessExpired", now - age_s * 1000, now, now - silent_s * 1000, armed)
    assert said is None if words is None else words in said


@pytest.mark.parametrize("status, reply, done", [
    (200, {"confirmed": True}, True), (200, {"confirmed": False, "sending": True}, False),
    (200, {"confirmed": False, "sending": False}, True), (409, {}, True),
    (502, {}, False), (503, {}, False), (None, {}, False),
])
def test_the_page_keeps_a_land_going_until_it_is_settled(status, reply, done):
    assert call("urgentFinished", status, reply) is done


@pytest.mark.parametrize("state, shown, words", [
    ("sending", False, "still sending"), ("sending", True, "still sending"),
    ("confirmed", True, "confirmed by the drone"), ("stopped", True, "STOPPED: why"),
    ("confirmed", False, None), ("stopped", False, None),  # old news on a fresh page
])
def test_a_reloaded_page_still_shows_a_land_in_progress(state, shown, words):
    said = call("urgentElsewhere", {"label": "Land", "state": state, "detail": "why"}, shown)
    assert said is None if words is None else words in said["text"]
    assert call("urgentElsewhere", None, shown) is None
