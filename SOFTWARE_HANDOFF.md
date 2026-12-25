# Deadcat software handoff

For a Claude Code session working in the `drone-gcs` repo. Written Dec 23, 2026, from
GitHub `main` at commit `4dad9a1` and the ArduCopter 4.7.3 source.

**Goal:** get the ground station and Raspberry Pi service working with the real drone,
so it can fly an autonomous survey and bring back geotagged photos by Jan 11, 2027.

## Rules for this session

- Start with Step 0. Do not pull, reset, stash or overwrite anything before it.
- Work on a branch, one task per commit, with tests. Ask before pushing.
- Develop against the simulator (SITL) and the fake camera.
- Never arm, spin motors, or write parameters on the real flight controller without
  asking Evan first. Props stay off for all bench work.
- `README.md`, `HARDWARE.md`, `PLAN.md` and `SPEC.md` describe the OLD flight controller
  (Kakute H7). Where they conflict with this file, this file is right.

## The drone as it is now

| Item | Value |
|---|---|
| Flight controller | Matek H7A3-SLIM, ArduCopter 4.7.3, USB-C works |
| Pi link | `SERIAL4` / UART4, MAVLink2, 921600 baud. This UART has no DMA |
| Pi wiring | FC TX4 to pin 10, FC RX4 to pin 8, GND to pin 9 |
| Pi power | Separate 5 V regulator on pins 4 and 6 |
| GPS / RC | `SERIAL3` / `SERIAL2` |
| Motors | Outputs 1-4, remapped: `SERVO1..4_FUNCTION` = 36, 33, 34, 35. Do not change |
| Motor direction | `SERVO_BLH_RVMASK` = 5. Do not change |
| Board mounting | `AHRS_ORIENTATION` = Yaw180 |
| Companion | Raspberry Pi 4B (8 GB), Raspberry Pi OS Trixie (Debian 13), Python 3.13, Camera Module 3 |
| Pi network | Joins the home WiFi by itself. User `pi`, address `192.168.86.36` on Dec 24, 2026; try `raspberrypi.local` if it has moved. It has **no hotspot**, so nothing links it to the laptop in the field until one is set up |
| Pi software | Current code in `~/drone-gcs`, not yet started at boot. The old copy is in `~/drone-gcs-old`. The old service and `mavlink-router` are turned off |
| Laptop | Windows, Python run with `py` |

**Never run `~/flash_firmware.sh` on the Pi.** It writes Kakute H7 firmware over the Pi's
GPIO pins. That is the old board, and it must never go onto the Matek.

Motors and accelerometer are done. Compass and radio calibration are not confirmed yet.

## What already works

All 297 tests pass on Python 3.13, and also on 3.11, which is what Bookworm ships.
Planning, mission upload with readback, geofence, geotagging, offload and coverage checks
exist and were proven in SITL. Nothing has run against the real drone, and the real camera
driver has never been run at all.

---

## Step 0: find the missing server code

The web page calls endpoints that no Python file in the GitHub repo defines, in any commit:

- `api/companion/mode`, `api/companion/arm`, `api/companion/preview`
- `api/offload`, `api/offload/status`
- `api/reconstruct`, `api/reconstruct/status`
- `api/sites`

The page also sends `ground_speed_ms` and `terrain` with each mission, and the server
silently ignores both. This looks like backend work that was written but never pushed.

1. In the local repo, run `git status`, `git stash list`, `git branch -a`, `git log -5`,
   and `git fetch` followed by `git log HEAD..origin/main --oneline`.
2. Search the local files for `api/sites` and `companion/mode` in `.py` files.
3. **If found:** commit it to a branch first, then recheck every task below against it.
4. **If not found:** build it as Task 6.

Report the result to Evan before going on.

---

## Tasks that need only the laptop

### Task 1: ask the flight controller for telemetry (blocker)

ArduCopter's default stream rates are all 0, and the Pi service never requests any. On the
real link it would get heartbeats but no GPS, battery or position, so pre-flight can never
pass. The simulator scripts hide this because they each call `request_data_stream_send`.

- File: `gcs/companion/service.py`, `CaptureWorker._run`
- Request streams after connecting, and again after a reconnect or if data goes quiet
- **Done when:** the service itself, started against SITL with no helper script, shows GPS,
  battery and position in `/status`

### Task 2: start photo sessions automatically (blocker)

Photos are only saved while a session is running, but nothing in the web page or server
calls `/session/start`. A survey would fly perfectly and save zero photos.

- Start a session automatically when the drone arms or enters AUTO, and close it on disarm
- Keep the manual start/stop endpoints
- If a trigger arrives with no session, start one instead of dropping it
- **Done when:** a SITL mission uploaded from the browser saves photos with no manual step

### Task 3: fly at the planned speed (blocker)

The mission never sets a speed, so the drone uses its own `WP_SPD`, which defaults to 10 m/s.
The planner defaults to 8 m/s. Flying faster reduces overlap, and turns swing wider than
the stay-inside-the-boundary math allowed for, which could trip the geofence.

- Pass `ground_speed_ms` through the server and the Pi service
- Prefer a `DO_CHANGE_SPEED` item in the mission, so readback verifies it
- `terrain` is also ignored. Implement it or remove the checkbox
- **Done when:** SITL ground speed matches the plan and a test covers it

### Task 4: make pre-flight honest

- **Link check is wrong.** `wait_heartbeat()` returns nothing on timeout, but the code
  marks the link connected anyway. Reproduced: with a silent flight controller, the
  "Companion computer" check passes with "Flight controller link up". Treat no heartbeat
  as a failure, drop the link when messages stop, and reconnect.
- **Camera check always passes.** It only tests that a camera object exists. Take a test
  photo and check it. A fake camera must block launch on a real aircraft.
- **A missing camera crashes the service.** Only `ImportError` is caught, so a loose ribbon
  cable could stop the whole service at startup. Start anyway and report the fault.
- **Required settings are never checked.** Read and report the parameters listed below.

### Task 5: fit the code to this hardware

- Add `http://10.42.0.1:8001` to `DEFAULT_CANDIDATES` in `gcs/offload.py`. Auto-discovery
  can't find the Pi on its own hotspot without it.
- `deploy/drone-companion.service` assumes user `pi` and `/home/pi`. Make it match the real
  username, and make sure that user is in the `dialout` and `video` groups.
- Bookworm blocks system-wide `pip install`. Use a venv created with
  `--system-site-packages`, so it can still see `picamera2`, and point the service at it.
- Add a short Pi-only requirements file and an install script.
- `_simulated_reasons()` labels any `udp:` or `tcp:` flight controller as simulated. That
  will mislabel the real drone once a MAVLink router is used. Use an explicit setting.
- Update the docs from Kakute H7 to the Matek board.

### Task 6: build the missing endpoints (only if Step 0 finds nothing)

Order: offload, mode changes (LOITER, AUTO, RTL, LAND), saved sites, reconstruct, preview.

**Ask Evan before building arm/disarm.** Recommended: leave both out for now and hide the
buttons. Arming belongs on the RC transmitter, and a disarm click in flight drops the drone.

### Task 7: full rehearsal in SITL

Start the real Pi service and web server, not the `sitl_*.py` scripts. From the browser:
plan, upload, fly, offload, check coverage. Those scripts set things up that the real
service doesn't, which is how Tasks 1 to 3 stayed hidden.

---

## Tasks that need the Pi (no flying, props off)

The Pi can run on the bench from its USB-C port. Disconnect the drone's 5 V regulator first,
so it is never powered from two sources.

1. **Check the existing SD card** before reflashing: OS version, username, free space.
2. **Serial port:** in `raspi-config`, login shell over serial OFF, serial hardware ON.
   Reboot. Check `ls -l /dev/serial0`. It should point to `ttyS0`, or to `ttyAMA0` if
   Bluetooth has been disabled. Use `/dev/serial0` in config either way.
3. **Camera:** run `rpicam-hello`, then run `PiCameraModule3` for the first time. Expect
   to fix things. **Done Dec 24, 2026** on the standard-lens camera. Exposure is automatic,
   never slower than 1/1000 s and with gain up to 8 (`EXPOSURE_STEPS` in
   `gcs/companion/camera.py`). Focus is locked far away. Still to do: test it outdoors, for
   sharp distant objects and for bright sun.
4. **Time a full-size capture** and put the real number in `min_capture_interval_s`
   (`gcs/planning/camera.py`). **Done: 1.5 s** with the 2011 SD card, which stalls for up to
   6 s. Photos now wait in memory (400 MB at most) while it does. Time it again with a new
   card before lowering the 1.5 s.
5. **Flight controller link:** run `python -m gcs.companion` and check `/health` and
   `/status`. If data is corrupted or drops at 921600, try 460800 on both ends.
6. **Trigger test:** set the camera parameters, take the drone outside with props off, set
   `CAM_AUTO_ONLY` to 0 (otherwise nothing triggers outside AUTO) and `CAM1_TRIGG_DIST` to
   about 5, and walk it around. Photos should appear with correct positions. Afterwards set
   `CAM1_TRIGG_DIST` back to 0 and `CAM_AUTO_ONLY` back to 1.
7. **Install the systemd service** and confirm it starts by itself after a reboot.
8. **Then add mavlink-router,** so Mission Planner and the service can share the link.
   Get the direct serial link working first.

## Unexplained crash on Dec 24, 2026

One of three test processes on the Pi ended with "Aborted" (SIGABRT) **after** all its tests had
passed, while Python was shutting down.

- Commit `aee2206`, Python 3.13.5, three pytest processes at once. 844 tests passed
- Which of the three it was is not known, and its output was not kept, so there is no error message
- It did not happen again in a second full run, in 18 runs of the camera tests, in 40 runs of a small
  program that logs heavily while stopping, or in 8 starts and stops of the real service
- A guess, not confirmed: a background thread was still writing a log message as Python shut down

If it happens again there will be evidence. `bash deploy/test-pi.sh` runs the Pi's tests and keeps the
output, the position of every thread and the process memory in `~/crash-logs`. The service writes the
position of every thread to `~/crash-logs/companion.txt` if it crashes. It does not save its memory,
because writing that to a slow card would delay the restart.

## Telling the real drone from a simulator

The real flight controller (4.7.3) never answers a question about a setting it does not have, although the
4.7.3 source says it should. It does report its board: number **1149**, the Matek H7A3-SLIM. The service now
takes that as proof (`REAL_BOARD_ID` in `gcs/companion/service.py`). **Another flight controller needs its own
number there**, or the page says UNKNOWN. Silence is never proof.

The battery is fixed at 6 cells (`DRONE_BATTERY_CELLS`). The simulator's battery is 12.6 V, so run the
service with `DRONE_BATTERY_CELLS=3` for one with its usual settings. If that is left on for the real drone,
pre-flight fails and uploads are refused.

## Flight controller parameters this software needs

Set these in Mission Planner, with Evan's approval:

| Parameter | Value | Why |
|---|---|---|
| `CAM1_TYPE` | 1 (Servo) | Without a camera type, no trigger messages are sent |
| `SERVO9_FUNCTION` | 10 (Camera Trigger) | The servo type needs an output. Nothing is wired to it. Confirm S9 is unused |
| `AUTO_OPTIONS` | 2 | Lets AUTO take off without raising the throttle |
| `CAM_AUTO_ONLY` | 1 for surveys, **0 for the walk test** | Stops distance triggers outside AUTO, so an early RTL does not keep taking photos. Defaults to 0. Pre-flight warns if it is not 1 |
| `RTL_ALT_M` | Above the tallest obstacle, below the fence ceiling | Defaults to 15 m. Called `RTL_ALT`, in cm, before 4.7 |
| `FLTMODE1..6` | One switch position on 3 (Auto), one on 5 (Loiter) and one on 0 (Stabilize) | The survey is started, and stopped by hand, from the transmitter. The simulator has these by default; check the real one |
| AltHold on the transmitter's mode switch | `FLTMODE` value 2. If the switch has no position left, `RCx_OPTION` = 70 puts it on another switch | It is the first fallback if GPS fails: it still holds height. Stabilize is the last resort |
| `BATT_MONITOR` | The type that matches the power sensor. Not 0 | Without it there is no battery reading and no low-battery return. The simulator has it by default; check the real one |

ArduCopter 4.7 renamed many parameters and changed units from cm to m. Check names against
4.7 docs, and read every write back.

## Photo processing on the laptop

The README says OpenDroneMap already ran on real imagery, so Docker may be set up already.
Check with `docker run --rm hello-world` and `docker images`, then process one small sample
dataset before relying on it.

## Suggested order

Step 0, then Tasks 1, 2, 3, 4, 5, 7. Task 6 fits wherever there is time, offload first.
Then the Pi tasks.
