# Before flying: set these up once

From the settings saved on Dec 24, 2026 (`C:\DroneData\link-test\before.param`), checked against
`SOFTWARE_HANDOFF.md`. **Nothing here has been changed yet.** Each item changes the flight controller, so
do one at a time, props off, and save the settings again afterwards. `FIELD_CHECKLIST.md` is the list for
each flying day.

## 1. Compass: no calibration is saved
- [ ] The compass is found and in use, but `COMPASS_OFS_X/Y/Z` are all 0
- [ ] Calibrate outdoors, away from metal, cars and phones. **Press Accept** if it asks, then restart the
      flight controller
- [ ] Save the settings and check them: the three numbers must no longer be 0

## 2. Radio: not calibrated
- [ ] All four sticks still have factory values (1100 / 1500 / 1900)
- [ ] Calibrate with **props off**. Do this before the flight modes, which use channel 5
- [ ] Check that each stick moves the right bar, in the right direction

## 3. Flight modes: all six positions are Stabilize
- [ ] **Auto** (3), to start a survey
- [ ] **Loiter** (5), to hold position and to take over
- [ ] **RTL** (6), to come home from the transmitter
- [ ] **AltHold** (2), the first fallback without GPS. If the switch is full, `RCx_OPTION` = 70 puts it on
      another switch
- [ ] **Stabilize** (0), the last resort. Already set
- [ ] Move every switch and read the mode in Mission Planner

## 4. Failsafes
- [ ] **Low battery only gives a warning now** (`BATT_FS_LOW_ACT` and `BATT_FS_CRT_ACT` are 0). A mission
      upload sets them to Return and Land. **A test flight before the first upload has no such protection**,
      so set them by hand first
- [ ] **Calibrate the battery voltage against a multimeter.** Every battery limit here depends on that
      reading being right. Props off, flight battery in: measure the battery with the multimeter, and
      compare it with the voltage in Mission Planner. If they differ, use **Setup > Optional Hardware >
      Battery Monitor**: type the multimeter's number into "Measured battery voltage". Then compare again
- [ ] After the first upload, check that `BATT_LOW_VOLT` is still 21.6 and `BATT_CRT_VOLT` still 21.0. An
      upload raises them to that if they are lower, and never lowers them
- [ ] **Battery size:** `BATT_CAPACITY` is 3300 mAh, but the battery in `HARDWARE.md` is 5000. If you fly the
      5000, set it to match, or the percentage left will read too low
- [ ] Radio loss is on (`FS_THR_ENABLE` = 1). Props off, turn the transmitter off, and check that Mission
      Planner reports it
- [ ] The geofence is off (`FENCE_ENABLE` = 0). A mission upload sets it up
- [ ] `RTL_ALT_M` is 15 m. It must be above the tallest obstacle and below the fence ceiling

## 5. Camera and takeoff
- [ ] `CAM1_TYPE` = 1, or no photo is ever requested
- [ ] `SERVO9_FUNCTION` = 10. First confirm nothing is wired to S9
- [ ] `CAM_AUTO_ONLY` = 1 for surveys, but 0 for the walk test
- [ ] `AUTO_OPTIONS` = 2, so Auto can take off by itself
- [ ] Do the walk test in `SOFTWARE_HANDOFF.md`: photos appear, with the right positions

## Do not change
`SERVO1..4_FUNCTION` = 36, 33, 34, 35. `SERVO_BLH_RVMASK` = 5. `AHRS_ORIENTATION` = Yaw180. All correct now.
