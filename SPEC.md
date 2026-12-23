# Drone Ground Control Station — v1 Specification

Ground station for a 7-inch Deadcat autonomous mapping platform. Replaces an
SSH/terminal workflow with a laptop app that plans a mission, uploads it, monitors
the flight live, offloads the imagery, and produces an orthomosaic and 3D model.

Status: **implemented and proven in simulation.** All ground-station software is
complete; hardware bring-up is blocked on the aircraft.

---

## 1. Hardware

| Component | Role |
|---|---|
| 7" Deadcat carbon frame | Airframe; props out of camera FOV |
| 6S LiPo | Power |
| 4-in-1 ESC | Motor drive |
| EMAX ECO II 2807 1300KV ×4 | Propulsion |
| 7" props | Thrust |
| FlySky FS-i6X + FS-iA6B RC | **Manual override / abort — the safety link.** iBus protocol on Kakute RX6 pad. FLTMODE_CH=5 for autonomous / hover / manual mode switching |
| Holybro GPS + magnetometer | Position and heading |
| Holybro Kakute H7 v1.5 | Flight controller; owns stabilization and the mission. ArduPilot Copter 4.7.0 (reflashed from INAV — see §2.4) |
| Raspberry Pi 4B | Companion computer; mission relay, camera, geotagging, file store |
| Pi Camera Module 3 (IMX708, 12 MP) | Mapping payload |

Kakute H7 ↔ Pi 4B over serial (UART, MAVLink). Pi 4B ↔ laptop over WiFi.

Confirmed part numbers, and the issues found reviewing them — carbon-fibre RF
attenuation, RC-link interference, compass siting, and endurance limits — are in
[HARDWARE.md](HARDWARE.md).

---

## 2. Key design decisions

### 2.1 AUTO mission, not GUIDED streaming

The previous system flew by streaming `SET_POSITION_TARGET_GLOBAL_INT` from the Pi,
which puts the companion computer in the loop for every waypoint (ArduPilot GUIDED
mode). If WiFi drops mid-flight, the aircraft loiters until a failsafe fires.

**v1 instead writes a true AUTO mission into the Kakute's own mission storage.**
Camera triggering is done by ArduPilot's `CAM_TRIGG_DIST` (shutter every N metres).

Consequences:
- The flight controller owns the mission end to end. Link loss is a *monitoring*
  outage, not a flight problem — the grid completes and the aircraft returns home.
- The Pi's job shrinks to: accept mission, relay telemetry, capture and geotag
  photos, hold files for offload.
- Matches how Mission Planner and QGroundControl behave, so behaviour is
  predictable and debuggable against known-good tools.

### 2.2 In-flight controls

The app uploads a mission and monitors it. In-flight, the GCS provides:

- **Pause** — switches to LOITER (hold position)
- **Resume** — switches back to AUTO
- **Return to launch** — switches to RTL
- **Land immediately** — switches to LAND
- **Arm motors** — with single confirmation dialog
- **Disarm motors** — with double confirmation and force-disarm option (`param2=21196`)

**The FlySky RC transmitter remains the pilot's authority at all times** and can
override any GCS-initiated mode. The RC link is the abort path.

### 2.3 Nadir vs crosshatch — orthomosaic vs 3D

A single-pass nadir lawnmower grid produces an excellent orthomosaic and DEM but a
poor textured 3D model: vertical surfaces are barely observed, so walls smear and
tall objects lose their edges.

The planner therefore supports three patterns, chosen by mission goal:

| Pattern | Passes | Flight time | Best for |
|---|---|---|---|
| Nadir grid | 1 | 1× | Orthomosaic, DEM, area/distance measurement |
| Crosshatch | 2 (perpendicular) | ~2× | **Default when 3D model is the goal** |
| Crosshatch + oblique | 2 + tilted camera | ~2× | Best 3D; needs a fixed camera tilt (~15–30°) |

The Camera Module 3 is fixed-mount, so oblique requires physically angling the
mount. Noted as a hardware follow-up, not a v1 blocker.

### 2.4 Firmware: INAV → ArduPilot

The original blueprint described the Kakute H7 as an ArduPilot controller, but the
existing `capture_daemon.py` talks **MSP** and shares its serial port with **INAV
Configurator**. MSP is INAV/Betaflight's protocol. The aircraft has therefore been
flying **INAV**, and the blueprint's MAVLink/ArduPilot description was inaccurate.

**Decision: reflash to ArduPilot.** This makes §2.1's AUTO-mission design valid —
ArduPilot has mature waypoint missions and `CAM_TRIGG_DIST`, neither of which INAV
offers in an equivalent form. It also means the entire ecosystem of Mission Planner,
QGroundControl, pymavlink, and SITL becomes available for development and debugging.

Cost: a full reflash, complete recalibration, and re-tune of a flying aircraft. It is
reversible — an INAV `dump all` taken beforehand restores the old setup.

**Board target must be confirmed from the silkscreen before flashing.** ArduPilot's
`KakuteH7` target covers the H7 **V1**; `KakuteH7Mini` covers the Mini **v1.1 and
v1.5**; V2 is separate again. "Kakute H7 v1.5" most likely indicates a **Mini v1.5**,
but this must be verified against the physical board, not assumed.

Consequence for the Pi: the flight-controller half of `capture_daemon.py` is
invalidated (MSP → MAVLink). The camera half largely survives. See
[PLAN.md](PLAN.md).

### 2.5 Data lives outside OneDrive

Code lives in `C:\Users\evan\Projects\drone-gcs`. Flight imagery and ODM outputs
are multi-gigabyte per flight and must **not** sit in a synced OneDrive folder.
Default data root: `C:\DroneData\flights\`.

---

## 3. Architecture

```
┌─────────────────────────── Laptop (Dell XPS 15 9520) ──────────────────────────┐
│                                                                                │
│   Browser UI  ──HTTP/WebSocket──▶  Local backend (Python, FastAPI)             │
│   Leaflet (2D)                       • flight records                          │
│   three.js (3D)                      • file store                              │
│   no build step                      • ODM orchestration (Docker)              │
│                                                                                │
│   Mission Planner  ──UDP 14550──▶ (calibration, setup, parameter tuning)       │
│                                                                                │
└────────────────────────────────────┬───────────────────────────────────────────┘
                                     │ WiFi (HTTP + UDP)
┌────────────────────────────────────▼───────────────────────────────────────────┐
│  Raspberry Pi 4B (systemd, starts on boot)                                     │
│                                                                                │
│   mavlink-router ── /dev/serial0 ── Kakute H7                                  │
│     ├─ TCP :5760 ──▶ companion service (Python, FastAPI)                       │
│     │                  • picamera2 capture + EXIF geotag                        │
│     │                  • SRTM terrain server                                    │
│     │                  • telemetry stream, photo store, offload endpoints       │
│     └─ UDP :14550 ──▶ Mission Planner / QGroundControl (any host on WiFi)      │
│                                                                                │
└────────────────────────────────────┬───────────────────────────────────────────┘
                                     │ UART / MAVLink (921600 baud)
                          ┌──────────▼──────────┐
                          │  Kakute H7 (ArduPilot  │ ──▶ ESC ──▶ motors
                          │  Copter 4.7.0)         │
                          └────────────────────────┘

USB-C port is physically dead — mavlink-router is the only path to the FC.
```

### Stack rationale

- **Python on both ends.** Mandatory on the Pi (`pymavlink`, `picamera2`); reusing
  it on the laptop means one language and shared mission/telemetry model code.
- **No Node, no bundler.** Node isn't installed and isn't needed. Plain ES modules,
  vendored libraries, served by FastAPI. Nothing to rebuild after an edit.
- **Docker for ODM only.** `opendronemap/odm` runs as a one-shot container against a
  flight folder. Docker Desktop is already installed.
- Laptop Python is 3.14; use a dedicated **3.12 venv** to avoid bleeding-edge
  package gaps in the geospatial stack.

---

## 4. Features

### Phase A — Connect & pre-flight ✅

*This is where the old terminal workflow hurt most. One screen, one verdict.*

- Auto-discover the Pi on the LAN (mDNS via zeroconf, fallback to saved URL)
- Auto-reconnect when the WiFi link drops, with visual stale-data indicator
- Pi health: service up, camera detected, free disk space, SRTM tiles available
- Vehicle health from MAVLink: GPS fix type, satellite count, HDOP, battery voltage
  and per-cell, EKF status, compass/accel calibration, home position set, armable
- **Pre-flight checklist that gates the launch button.** Every item green or no
  arming. Failures state the reason in plain language ("GPS: 6 sats, need 10+")
- Live camera preview — streams ~1 fps JPEG from the Pi's lores camera stream so
  you can see what the camera sees before launch
- Toast notifications for connection state, battery warnings, and errors

### Phase B — Mission planning ✅

- Satellite basemap; draw the survey polygon by clicking
- Inputs: altitude, front overlap, side overlap, ground speed, grid heading,
  pattern (nadir / crosshatch), terrain following, expected wind speed
- Live-computed as parameters change:
  - **Ground sample distance** in cm/px
  - photo count, total path distance, estimated flight time
  - battery margin verdict (green/amber/red against a configured reserve)
  - wind-adjusted endurance and ground coverage
- Generated grid drawn over the map before upload
- Takeoff/land point, RTL altitude, geofence polygon, max altitude
- Save, name, reload, and delete named survey sites
- **Terrain following** — when enabled, waypoint altitudes use
  `MAV_FRAME_GLOBAL_TERRAIN_ALT_INT` (frame 10) so the FC maintains altitude above
  ground using SRTM data, not above the launch point. The companion Pi serves
  SRTM `.hgt` tiles to the FC via `TERRAIN_REQUEST`/`TERRAIN_DATA`

**GSD math** (Camera Module 3, IMX708 — 4608×2592, 1.4 µm pixel, 4.74 mm focal):

```
GSD (mm/px)      = altitude_mm × 0.0014 / 4.74
footprint_width  = 4608 × GSD
footprint_height = 2592 × GSD
```

Sanity check at 100 m AGL: **≈ 2.95 cm/px**, footprint ≈ 136 m × 76 m.

Photo spacing for a given front overlap:
`spacing = footprint_height × (1 − front_overlap)`
Line spacing: `footprint_width × (1 − side_overlap)`

Defaults: 70% front / 70% side, matching the previous system.

### Phase C — Upload & launch ✅

- Write waypoints + `CAM_TRIGG_DIST` to the flight controller
- **Read the mission back off the FC and diff it against what was sent** — never
  trust a silent success
- Arm from GCS with single confirmation, or arm from FlySky transmitter
- Disarm from GCS with double confirmation and force-disarm option
- Explicit state display: mission loaded → armed → in progress

### Phase D — In-flight monitoring ✅

- **Live 2D map, aircraft position refreshed at least every 5 s** (design target
  2 Hz; 5 s is the guaranteed floor on a degraded link)
- Track flown drawn over track planned
- HUD: altitude AGL, groundspeed, battery gauge, GPS, wind, photo count, HDOP,
  flight mode
- **Battery gauge** with visual bar and toast warnings at 30% and 15%
- **Wind estimation** displayed live during flight
- **In-flight controls:** pause (LOITER), resume (AUTO), RTL, land, arm, disarm
- Live camera preview — ~1 fps JPEG stream from the Pi
- Auto-reconnect when WiFi drops, with stale-data visual indicator
- **GCS-side telemetry recording** — JSONL black-box log with flush-after-write for
  crash safety. Browsable and downloadable from the GCS after the flight
- Toast notifications for battery, connection, and error events

### Phase E — Offload & validation ✅

- One click: pull photos from Pi to laptop, with progress and resume-on-interrupt
- Validate every image carries EXIF GPS; flag missing or blurry frames
- **Coverage analysis map layer** — per-cell overlap heatmap over the survey polygon,
  showing gaps while still on site. Includes marginal/adequate/good thresholds
- Write a per-flight folder with imagery plus mission and telemetry metadata

### Phase E2 — Vehicle health from flight logs ✅

Directly targets the reported position-hold drift (HARDWARE.md Finding 3). The app
already pulls the flight log; analysing it costs one more step and closes a loop that
previously required guesswork.

- **Compass health check** — compare logged magnetic field magnitude against the World
  Magnetic Model expectation for the flight location, and flag drift or interference
- **Motor-current correlation** — flag compass error that scales with throttle, the
  signature of ESC interference
- **One-click log export prepared for the
  [MAGFit web tool](https://firmware.ardupilot.org/Tools/WebTools/MAGFit/)**, so
  calibration comes from real flight data rather than hand-rotating the airframe
- Vibration levels and EKF innovation summaries, flagged against ArduPilot's thresholds
- Diagnostics panel in the GCS UI shows results inline during flight

### Phase F — Processing & output ✅

- One click kicks off `opendronemap/odm` in Docker against the flight folder
- Live progress and log tail in the UI; job survives a UI reload
- Outputs surfaced in-app:
  - **Orthomosaic** (GeoTIFF) tiled onto the 2D map
  - **Dense point cloud** and **textured mesh** in a browser 3D viewer (three.js)
  - **DEM/DSM**
- Measurement tools on the orthomosaic: distance and area
- Flight replay with animated camera positions, photo-in-picture, and
  altitude/speed sparkline graphs with a moving playhead
- Coverage analysis heatmap layer
- Survey statistics cards, extent table, product downloads
- PDF report export

---

## 5. Flight folder layout

```
C:\DroneData\flights\2026-08-02_143012_north-field\
├── mission.json          plan: polygon, params, generated waypoints
├── telemetry.jsonl       full recorded flight log
├── photos\               geotagged JPEGs pulled from the Pi
├── coverage.json         computed photo footprints
├── odm\                  ODM working directory and outputs
│   ├── odm_orthophoto\
│   ├── odm_texturing\
│   └── odm_dem\
└── flight.json           summary: times, battery, photo count, validation results
```

---

## 6. Explicitly out of scope for v1

- Fly-to-point, manual stick control from the app (use the FlySky transmitter)
- Full-rate video downlink (camera preview is ~1 fps JPEG, not video)
- Multi-aircraft
- Cloud hosting / client-facing map sharing (architecture keeps this open for v2)
- Automatic re-fly of detected coverage gaps (v1 shows gaps; you re-plan manually)
- Battery-aware multi-pack mission splitting (small sites fit one pack)

---

## 7. Open questions

1. **Exact board variant** — resolves the ArduPilot flash target. Requires reading
   the physical board. Blocking for the hardware track only.
2. **Typical survey size** — drives whether ODM runs comfortably (a few hundred
   images) or needs tiled/split processing (thousands).
3. **Camera mount tilt** — is angling the Camera Module 3 for oblique capture
   acceptable, or must it stay nadir?

Resolved:
- The old Pi code is `capture_daemon.py` — a passive MSP geotagging trigger
  with no flight control. Its camera design is worth keeping; its FC interface is not.
- **Pi network setup** — phone hotspot; mDNS discovery with manual URL fallback.
  The GCS auto-reconnects when the link drops.
