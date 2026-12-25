# Flight controller link tests

| Test | What it does | Status |
|---|---|---|
| 1. Listen | The Pi only listens. Nothing is sent | **Passed Dec 24, 2026.** 60 heartbeats in 60 s, twice: alone, and with Mission Planner connected. None damaged or missing, 0 bytes sent |
| 2. Live data | Our service asks for readings, and the page shows them for 5 minutes | **Passed Dec 24, 2026.** 7,272 messages, none damaged or missing. No setting changed |

Neither test changes a setting, uploads anything, changes the flight mode or arms.

## Check the wiring first (everything unplugged)

| Pi pin | Goes to |
|---|---|
| **9** | Ground (GND) on the flight controller |
| **10** | **TX4** on the flight controller |
| **8** | **RX4** on the flight controller |

Pin 1 is at the end of the double row nearest the SD card. Odd numbers are the inner row, even
numbers are the row along the board's edge. Pins 2 and 4 carry 5 V and are close to these: nothing
from TX4 or RX4 may touch them.

**If nothing is heard, start here.** Swapped TX4 and RX4 is the most likely cause. Unplug both boards
before moving a wire.

## Power

- Props off. **Drone battery unplugged the whole time.** Transmitter off
- The Pi runs from USB-C, the flight controller from the laptop's USB
- The 5 V regulator may stay on Pi pins 4 and 6, because removing it means taking the drone apart. The
  Pi's USB power then reaches the regulator's output, so:
  - Before power, feel the regulator, so you know what cold is like
  - Feel it 1 minute after the Pi is powered, again after 5 minutes, and at every step after that
  - **If it gets warm, or anything on the drone lights up or beeps when only the Pi is powered, unplug
    the Pi.** Power is getting through the regulator, and it must come off pins 4 and 6 before going on

## Who uses which connection

| Program | Runs on | Connection | Flight controller port |
|---|---|---|---|
| Mission Planner | Laptop | USB cable, a COM port | `SERIAL0` (USB) |
| Listening script (test 1) | Pi | `/dev/serial0`, 921600 baud | `SERIAL4` |
| Our service (test 2) | Pi | The same `/dev/serial0` | `SERIAL4` |
| Our web page (test 2) | Laptop | WiFi to the Pi only | None |

USB and `SERIAL4` are separate ports, so Mission Planner and the Pi do not clash. The listening script
and the service use the same port, so never run them together.

## Test 1: listen

`tools/listen_link.py` opens the port for reading only, so the Pi refuses any write. It also turns off
echo, because a Linux serial port otherwise sends back what it receives. The Pi's own count of bytes
sent is read before and after.

1. **Wiring and power check**, everything unplugged, as above.
2. **Pi alone.** Power the Pi. Listen for 10 s. *Expected: no messages, 0 bytes sent.* Check the regulator.
3. **Flight controller, with Mission Planner only.** Plug in its USB and connect at the COM port. Then
   Config > Full Parameter List > **Save to file**, as `C:\DroneData\link-test\before.param`. **Never press
   Write Params**, and do not open the setup or calibration pages. Press Disconnect and leave the USB in.
   Claude checks the file with `tools/check_settings.py`, which only reads it.
4. **Pi listens for 60 s**, with Mission Planner disconnected. *Expected: one heartbeat a second and
   little else, because nothing has asked for more.*
5. **Both together, 60 s.** Reconnect Mission Planner and listen again.
6. **Finish.** Disconnect Mission Planner, unplug the flight controller's USB, then shut the Pi down.

**It passes if** each 60 s hears at least 55 heartbeats, from an ArduCopter quadcopter, all disarmed, with
none damaged or missing and 0 bytes sent.

## Test 2: live data for 5 minutes

**Ask Evan before running it again.** The new code must be on the Pi first.

The service runs with `DRONE_WATCH_ONLY=1`. Every message is checked just before it is written to the port.
Only questions get through: "send me this reading this often", "what is this setting?" and "which board are
you?". Anything else is blocked and counted, and the page's buttons are refused.

**Can asking for data change saved rates?** Checked in the 4.7.3 source:

- Our service's requests change the rates in memory only. No setting changes
- Mission Planner asks in an older way, which changes the live `MAV1_...` rates. 4.7.3 does not save
  those either, but they can appear in a saved file

1. Same wiring and power checks. Mission Planner: connect, save `before2.param`, disconnect.
2. On the Pi, by hand and not as a service:

   ```bash
   cd ~/drone-gcs && DRONE_WATCH_ONLY=1 DRONE_PHOTO_ROOT=~/link-tests/photos .venv/bin/python -m gcs.companion
   ```

3. Open the web page on the laptop and connect to the Pi. **Press nothing else.**
4. On the Pi, in a second window: `.venv/bin/python tools/watch_link.py --minutes 5`
5. Tilt and turn the drone by hand. The page's heading should follow, and it should say disarmed. No
   battery reading and a poor GPS fix are normal on the bench.
6. Stop the service. Mission Planner: connect, press **Refresh Params**, save `after2.param`, disconnect.
7. Claude compares the two files and shows every difference:

   ```powershell
   .venv\Scripts\python.exe tools\check_settings.py C:\DroneData\link-test\before2.param --compare C:\DroneData\link-test\after2.param
   ```

**It passes if** every reading arrives at 90% or more of the rate asked for, under 1% of messages are
damaged or missing, the connection never drops, nothing was blocked, and no setting changed. Values the
flight controller changes by itself, such as ground pressure and run time, are listed separately.

## Stop at once if

- it says armed, or a motor moves or makes a sound
- anything gets hot or smells, or the Pi reports low voltage
- the laptop loses the USB device, or either board restarts

Unplug the flight controller's USB first, then the Pi.

Damaged messages point to the speed. 460800 is the fallback, but that is a settings change, so Claude
asks first.
