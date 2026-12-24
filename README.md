# drone-gcs

Ground control station for a 7-inch Deadcat autonomous mapping drone. Plans a
photogrammetry survey, uploads it to the aircraft, monitors the flight, offloads the
imagery, and produces an orthomosaic and 3D model.

Built to replace an SSH-and-shell-scripts workflow, and to fly missions that the
flight controller owns end to end — so losing the radio link costs the live map, not
the aircraft.

**Hardware:** Matek H7A3-SLIM (ArduCopter 4.7.3) · Raspberry Pi 4B companion
computer · Pi Camera Module 3 · Holybro M10 GPS · FlySky FS-i6X RC · 6S / 7-inch
platform

## Status

Every stage works and is proven end to end in simulation: a survey is drawn on a
map, uploaded to ArduPilot, flown start to finish, photographed and geotagged,
offloaded, reconstructed, and viewed as an orthomosaic and 3D model.

| Component | State |
|---|---|
| Survey planning — grids, GSD, spacing, endurance, wind | ✅ Working |
| Auto-heading optimisation for maximum coverage | ✅ Working |
| Geofence — exactly the drawn boundary, with the flight 5 m inside it | ✅ Working |
| Ground station UI — map, planning, pre-flight, live tracking | ✅ Working |
| Mission build, upload, and readback verification | ✅ Working |
| In-flight controls — pause, resume, return, land | ✅ Working |
| Live camera preview from the Pi | ✅ Working |
| GCS-side telemetry recording (JSONL black box) | ✅ Working |
| Battery gauge with low-battery warnings | ✅ Working |
| Wind estimation in telemetry and planning | ✅ Working |
| Auto-reconnect with mDNS companion discovery | ✅ Working |
| Save and reload named survey sites | ✅ Working |
| Flying a full mission (ArduPilot SITL) | ✅ Verified |
| Companion service — capture, geotagging, terrain server, systemd | ✅ Verified in SITL |
| Resumable photo offload | ✅ Verified |
| Coverage analysis — per-cell overlap heatmap | ✅ Working |
| Photogrammetry pipeline and 3D viewer | ✅ Verified on real imagery |
| Results — measurement tools, flight replay, PDF export | ✅ Working |
| Flight-log diagnostics — vibration, compass, EKF | ✅ Working |
| Real aircraft | ⬜ Awaiting hardware |

**The one piece never executed** is the Raspberry Pi camera driver, which cannot run
off a Pi. See [PLAN.md](PLAN.md) for what else moves from simulator to aircraft, and
what does not.

### Proven in simulation

A 200 m survey planned, uploaded, flown, and captured:

```
Captured 151 photos (0 failed) from 151 triggers
Geotagged: 151/151      Heading: 151/151
Altitude:  644.1 m      (584 m home + 60 m survey altitude)
Spacing:   median 13.8 m   (planner asked for 13.8 m)
```

Offloaded, then deliberately corrupted and re-run: 3 re-fetched, 148 skipped,
0.1 MB transferred instead of 7.5 MB, all 151 revalidating clean afterwards.

## What it does

### Plan

Draw a survey polygon on a satellite map. The planner computes flight lines, photo
spacing, GSD, endurance, and battery margin as you adjust altitude, overlap, speed,
and pattern. Save and reload named sites. Wind speed adjusts endurance and ground
coverage estimates.

Altitude is measured above the launch point. There is no terrain following, so on hilly
ground choose an altitude that clears the highest point.

### Fly

Connect to the companion Pi: join its hotspot and it is found by itself, or type its
address. Pre-flight checks gate the launch. Upload the mission with readback verification. Monitor the
flight live on a 2D map with telemetry: altitude, speed, battery gauge, GPS, wind,
photo count.

Flight controls: pause (hold position), resume autonomous mission, return to launch,
and land immediately. A button reports success only once the drone itself reports the new
mode. Resume works only when the drone is armed and already in the air. Arming and
disarming are done on the RC transmitter only; the Pi refuses both. The FlySky RC transmitter remains the pilot's authority at all times.

Live camera preview streams from the Pi at ~1 fps so you can see what the camera
sees before a flight. It stops while the drone is armed, so it never delays a survey photo.

If the WiFi link drops, the GCS reconnects automatically. The aircraft continues its
mission independently — the flight controller owns the survey, not the ground
station. GCS-side telemetry is recorded to a JSONL file as a black-box log.

### Analyse

Offload geotagged photos with resume-on-interrupt. Every file, including the photo log, is
checked against the Pi's copy, and nothing is deleted from the Pi. Leave the name blank for
the latest flight. Coverage analysis shows a
per-cell overlap heatmap over the survey polygon — find gaps while still on site.

Flight-log diagnostics parse ArduPilot `.BIN` logs for vibration, compass health,
motor-current interference, GPS quality, attitude bias, and MAGFit readiness.

### Reconstruct

One click runs OpenDroneMap against the flight folder. Results in the browser:
orthomosaic on the map with measurement tools, textured 3D model, elevation and
overlap layers, camera positions, flight replay with photo-in-picture, and a PDF
report export.

## Design decisions worth knowing

**Missions are owned by the flight controller, not the companion computer.** The
previous system streamed position targets from the Raspberry Pi, which meant a WiFi
dropout left the aircraft loitering. Here the survey is written into the flight
controller as an AUTO mission with camera triggering handled by `CAM_TRIGG_DIST`, so
the radio link is for monitoring only.

**Every mission upload is verified by reading it back.** An accepted acknowledgement
is not evidence the autopilot stored what was meant. Uploads are diffed item by item,
including a test for the failure that silently ruins a survey: the mission flies
perfectly and the camera never fires.

**Photo spacing is computed, not assumed.** Trigger distance derives from camera
geometry, altitude, and requested overlap. The previous system fired every 10 m
regardless of altitude — over twice the density needed for 70% overlap at 100 m.

**The planner refuses to quietly produce a bad survey.** It warns when ground speed
outruns the shutter, when overlap is low enough to risk reconstruction holes over
grass or asphalt, and when a nadir-only grid is being used where a 3D model is the
goal.

**No third-party dependencies in the planning core.** Polygon clipping is a scanline
implementation rather than Shapely, so the foundation cannot be blocked by package
availability.

**Endurance is modelled, not assumed.** Flying faster does not simply cost flight
time on a multirotor: most power goes into staying up, and forward flight gives the
rotors cleaner air, so endurance *rises* with speed before drag overwhelms it. The
planner computes that curve and recommends the speed covering the most ground per
battery. One timed hover calibrates the model to measured reality.

**Coverage gaps are found before you leave the site.** Every survey has a thin
perimeter, so only under-covered ground *surrounded by good coverage* is reported —
including ground photographed zero times, which is the case that matters most.

**The grid heading is chosen automatically.** When auto-align is
enabled, the planner tries every heading from 0–179° and picks the one that
maximises total flight-line length after the inset. This gets the most coverage out
of the weakest outer lines without manual tuning.

**Results are inspectable, not just viewable.** The reconstruction viewer includes
measurement tools (distance and area on the orthomosaic), a flight replay that
animates the camera positions with the captured photo at each waypoint, and a
one-click PDF report export.

## Documentation

- **[SPEC.md](SPEC.md)** — what the system does, architecture, and the reasoning
- **[PLAN.md](PLAN.md)** — build order, plus findings from getting SITL to fly
- **[HARDWARE.md](HARDWARE.md)** — component analysis: RF attenuation from the carbon
  frame, RC-link interference, compass siting, endurance limits

## Setup

```
py -3.14 -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe -m pytest
```

## Run the ground station

```
.venv\Scripts\python.exe -m gcs.server
```

Opens at http://127.0.0.1:8000 — draw a survey, watch the plan update as you move a
slider, connect to the aircraft, run the checklist, and upload.

## Install on the Raspberry Pi

Needs Raspberry Pi OS Bookworm (64-bit) and, for the install only, an internet
connection. If the Pi's WiFi is its own hotspot, plug in an Ethernet cable.

On the laptop, pack the committed code and copy it over, using the Pi's own username:

```
git archive --prefix=drone-gcs/ -o drone-gcs.tar HEAD    # committed files only
scp drone-gcs.tar USERNAME@10.42.0.1:
```

On the Pi:

```
tar xf drone-gcs.tar
bash drone-gcs/deploy/install-pi.sh
cd drone-gcs && .venv/bin/python -m gcs.companion      # try it by hand, then Ctrl+C
bash deploy/install-pi.sh --service                    # then start it at every boot
```

Settings such as the serial speed are in `/etc/drone-companion.env` on the Pi. Sharing the
link with Mission Planner is optional; see `deploy/mavlink-router.conf`.

## Try it without hardware

Planning and endurance, no simulator needed:

```
.venv\Scripts\python.exe tools\preview_plan.py
.venv\Scripts\python.exe tools\power_curve.py --hover-min 18
.venv\Scripts\python.exe tools\battery_budget.py
```

Against a simulated aircraft — start Mission Planner's **Simulation → Multirotor**,
or run `ArduCopter.exe` directly with `tools/sitl_keepalive.py` holding port 5760:

```
.venv\Scripts\python.exe tools\sitl_probe.py     # telemetry and pre-flight check
.venv\Scripts\python.exe tools\sitl_upload.py    # plan, upload, verify
.venv\Scripts\python.exe tools\sitl_fly.py       # fly the whole survey
.venv\Scripts\python.exe tools\sitl_capture.py   # fly it and capture photos
```

After a flight:

```
.venv\Scripts\python.exe tools\offload.py --list
.venv\Scripts\python.exe tools\inspect_photos.py <folder>\images
.venv\Scripts\python.exe tools\check_coverage.py <folder>
.venv\Scripts\python.exe tools\analyse_log.py <log>.BIN
```

## Layout

```
gcs/planning/       survey geometry, camera model, endurance, wind
gcs/link/            MAVLink — vehicle state, pre-flight gating, missions
gcs/companion/       Raspberry Pi service — capture, geotagging, terrain server, HTTP API
gcs/processing/      OpenDroneMap orchestration
gcs/diagnostics/     flight-log analysis
gcs/server/          ground station web app
gcs/coverage.py      coverage-gap detection
gcs/offload.py       resumable photo transfer + companion client
deploy/              systemd unit for the Pi
tools/               command-line utilities and simulator drivers
tests/               tests
```

Flight imagery and photogrammetry outputs live outside the repository — they run to
gigabytes per flight.
