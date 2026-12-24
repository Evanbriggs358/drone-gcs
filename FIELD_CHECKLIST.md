# Field checklist

Based on the simulator rehearsal of 2026-12-23. Not yet tried with the real drone or Pi.
Your transmitter is always in charge. If anything looks wrong, use it, not the page.

## At home
- [ ] Batteries charged (drone, transmitter, laptop). Space on the Pi and the laptop
- [ ] Plan the survey and click **Save flight**. On the Pi's hotspot the laptop has no
      internet, so the map pictures may not load in the field
- [ ] The transmitter can reach **Loiter**, **Auto**, **AltHold** and **Stabilize**, and you know
      which switch position is which
- [ ] **Airspace checked** for this place and day (B4UFLY or a LAANC app), and approved if needed
- [ ] **TRUST card** with you, on paper or your phone
- [ ] **Registration number on the outside of the drone**, where you can read it, and the
      registration certificate with you
- [ ] `RTL_ALT_M` is higher than the tallest tree or wire, and lower than the fence ceiling

## At the field
- [ ] Check the area, people and wind. The flight stays 5 m inside the edge you draw, so
      keep that edge clear of obstacles, and draw about 10 m past what you want mapped
- [ ] Props on last, tight, correct direction. Everyone clear
- [ ] Power on. Wait a minute or two for GPS to settle
- [ ] **Remote ID on** and broadcasting: see it in a Remote ID phone app before you take off
- [ ] Join the Pi's WiFi. Open the page, **Connect** to `http://10.42.0.1:8001`
- [ ] There is **no** SIMULATION or UNKNOWN banner, and the map shows the drone where it is

## Plan, check, upload
- [ ] **Saved flight**, then check area, altitude, speed and the fence on the map
- [ ] **Run pre-flight checks**. Red for "Mission" is normal before the upload
- [ ] **Upload mission**. Wait for "verified by readback" and "Geofence active"
- [ ] Pre-flight now says **Ready to arm**. Read every warning. Battery warning = swap it
- [ ] Changed anything? Check and upload again. Never upload while armed
- [ ] Result cleared itself? It was over 2 minutes old. Run the checks again

## Fly
- [ ] Throttle down, switch to **Loiter**, arm with the transmitter
- [ ] **Test RTL on the transmitter** before the first survey of the day: hover in Loiter, fly
      20 m away, flick the RTL switch, and watch it climb, come back and land. Then disarm,
      run the pre-flight checks again, and arm again
- [ ] Switch to **Auto**. It takes off by itself
- [ ] **Once it is up, centre the throttle stick and leave it there.** With the stick down,
      the drone sinks as soon as you switch to Loiter. The page warns you in red
- [ ] If the page says **THE CARD CAN'T KEEP UP**, press **Return**. It never does that by itself
- [ ] The PHOTOS number goes up along the lines. Watch the drone, battery and distance
- [ ] To stop: **Pause** holds, **Resume** carries on, **Return** comes home, **Land** lands
      where it is. Land and Return keep trying until the drone confirms, but if the page
      says NOT CONFIRMED or FAILED, use the transmitter
- [ ] While paused, the sticks do nothing. **To take over: centre the throttle, then move the
      mode switch to Loiter.** If it is already on Loiter, move it off and back
- [ ] Loiter does not hold it (no GPS)? Switch to **AltHold** first: with the throttle centred it
      holds height, but it drifts with the wind, so steer it home and land. **Stabilize** is the
      last resort: there you hold height by hand too
- [ ] It lands and disarms by itself. Throttle down, switch out of Auto, confirm **disarmed**
- [ ] Wait for **Safe to power off** on the page. Photos still in the Pi's memory are lost if
      the battery comes out first

## Before you leave
- [ ] **Offload photos**, name left blank. Wait for "every file checked". If it stops, click again
- [ ] Check coverage (use the flight name the page showed):

      .venv\Scripts\python.exe tools\check_coverage.py C:\DroneData\samples\FLIGHT_NAME

- [ ] **PASS**: done. **FAIL**: fit a fresh battery and fly again before leaving
- [ ] Do not clear the Pi's card until the photos are backed up. Unplug the battery
