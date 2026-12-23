# drone-gcs

Ground station (Windows laptop) and Raspberry Pi service for Evan's 7-inch Deadcat
mapping drone.

**Read [SOFTWARE_HANDOFF.md](SOFTWARE_HANDOFF.md) before starting work.** It has the
task list and the current hardware. Where README, HARDWARE, PLAN or SPEC disagree with
it, the handoff is right: they still describe the old Kakute H7.

## Safety rules

- Never connect to the real flight controller, arm it, spin motors, or write parameters
  to it without asking Evan first. Props stay off for all bench work.
- Uploading a mission also writes fence and failsafe parameters (`_upload_fence` and
  `_set_failsafes` in `gcs/companion/service.py`). Treat an upload as a parameter write.
- Never pull, merge, reset, stash, delete or overwrite Evan's existing work.
- Never push to GitHub without asking.
- Develop against the simulator (SITL) and the fake camera.
- Don't start the Raspberry Pi tasks until Evan says the Pi is connected.

## How to work

- Branch: `hardware-bringup`. One task per commit, with tests. Show Evan a summary and
  get approval before each commit, then wait before starting the next task.
- Keep flight photos, `_odm_input/` and large files out of git.

## Current hardware

- Flight controller: Matek H7A3-SLIM, ArduCopter 4.7.3
- Pi link: `SERIAL4` / UART4, MAVLink2, 921600 baud, no DMA. `/dev/serial0` on the Pi
- Companion: Raspberry Pi 4B, Bookworm (Python 3.11), Camera Module 3
- Pi network: its own hotspot, Pi at `10.42.0.1`, service on port 8001
- Do not change: `SERVO1..4_FUNCTION` = 36, 33, 34, 35; `SERVO_BLH_RVMASK` = 5;
  `AHRS_ORIENTATION` = Yaw180
- ArduCopter 4.7 renamed many parameters and changed cm to m (`WPNAV_SPEED` is now
  `WP_SPD`, `RTL_ALT` is now `RTL_ALT_M`). Check names against 4.7 and read back writes.

## Commands

Use the project's `.venv` (Python 3.14 on the laptop). Code that runs on the Pi must
also work on Python 3.11.

```
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe -m pytest
.venv\Scripts\python.exe -m gcs.server --no-browser    # http://127.0.0.1:8000
```

Data lives in `C:\DroneData` (`samples`, `flights`, `sitl`), never in the repo.
