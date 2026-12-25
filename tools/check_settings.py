"""Check a settings file saved from Mission Planner. Only reads files.

    python tools/check_settings.py C:\\DroneData\\link-test\\before.param
    python tools/check_settings.py before.param --compare after.param

The first compares it with SOFTWARE_HANDOFF.md, and says whether the accelerometer,
compass and radio look calibrated. The second also lists every difference.

"Looks calibrated" uses the same tests ArduCopter 4.7.3 uses before arming, as far as a
file can show them. It cannot show that a calibration was done well.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

#: From SOFTWARE_HANDOFF.md. These are right already and must not change.
FIXED = {
    "SERVO1_FUNCTION": 36, "SERVO2_FUNCTION": 33, "SERVO3_FUNCTION": 34, "SERVO4_FUNCTION": 35,
    "SERVO_BLH_RVMASK": 5, "AHRS_ORIENTATION": 4,  # Yaw180
    "SERIAL4_PROTOCOL": 2, "SERIAL4_BAUD": 921,
}
#: Also in the handoff: which device is on which port.
PORTS = {"SERIAL3_PROTOCOL": (5, "GPS"), "SERIAL2_PROTOCOL": (23, "radio receiver")}
#: Needed before a survey, and not expected to be right yet.
FOR_A_SURVEY = {"CAM1_TYPE": 1, "SERVO9_FUNCTION": 10, "CAM_AUTO_ONLY": 1}

#: Set by the flight controller itself, at every start or while it runs.
BY_ITSELF = re.compile(
    r"^(STAT_|INS_GYR\w*OFFS|INS_GYR\w*CALTEMP|BARO\d_GND_PRESS|COMPASS_DEC$|MIS_TOTAL$|"
    r"FENCE_TOTAL$|RALLY_TOTAL$|SYSID_|ARSPD\w*_OFFSET$)"
)
#: Mission Planner asks for its own data this way. In 4.7.3 it is not saved.
RATES = re.compile(r"^(MAV\d+|SR\d)_(RAW_SENS|EXT_STAT|RC_CHAN|RAW_CTRL|POSITION|EXTRA\d|PARAMS|ADSB)$")

# ArduCopter 4.7.3, libraries/RC_Channel/RC_Channel.h
RADIO_MIN_AT_MOST, RADIO_MAX_AT_LEAST = 1300, 1700


def read_settings(path: Path) -> dict[str, float]:
    settings: dict[str, float] = {}
    for number, line in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), 1):
        line = line.split("#")[0].strip()
        if not line:
            continue
        parts = re.split(r"[,\s]+", line)
        try:
            settings[parts[0]] = float(parts[1])
        except (IndexError, ValueError):
            raise ValueError(f"{path.name}, line {number} is not a setting: {line[:60]}") from None
    if len(settings) < 300:  # ArduCopter has over a thousand
        raise ValueError(f"{path.name} has only {len(settings)} settings, so it is not complete")
    return settings


def compare_with_handoff(s: dict[str, float]) -> list[tuple[str, str]]:
    """(mark, text) for each thing the handoff asks for. The marks are OK, WRONG and TO DO."""
    found = []
    for name, want in FIXED.items():
        have = s.get(name)
        found.append(("OK", f"{name} = {want}") if have == want else
                     ("WRONG", f"{name} is {_show(have)}, and the handoff says {want}"))
    for name, (want, device) in PORTS.items():
        have = s.get(name)
        found.append(("OK", f"{name} = {want} ({device})") if have == want else
                     ("WRONG", f"{name} is {_show(have)}. The handoff has the {device} there, "
                               f"which is {want}"))
    for name, want in FOR_A_SURVEY.items():
        have = s.get(name)
        found.append(("OK" if have == want else "TO DO",
                      f"{name} is {_show(have)}; a survey needs {want}"))
    options = s.get("AUTO_OPTIONS")
    found.append(("OK" if options is not None and int(options) & 2 else "TO DO",
                  f"AUTO_OPTIONS is {_show(options)}; a survey needs 2 included"))
    battery = s.get("BATT_MONITOR")
    found.append(("OK" if battery else "TO DO",
                  f"BATT_MONITOR is {_show(battery)}; 0 means no battery reading"))
    found.append(("LOOK", f"RTL_ALT_M is {_show(s.get('RTL_ALT_M'))}; it must be above the "
                          "tallest obstacle and below the fence"))

    modes = {s.get(f"FLTMODE{i}") for i in range(1, 7)}
    for number, mode in ((3, "Auto"), (5, "Loiter"), (0, "Stabilize"), (2, "AltHold")):
        on_a_switch = number == 2 and any(s.get(f"RC{i}_OPTION") == 70 for i in range(1, 17))
        ok = number in modes or on_a_switch
        found.append(("OK" if ok else "TO DO",
                      f"{mode} is {'' if ok else 'not '}on the transmitter's switches"))
    return found


def _show(value: float | None) -> str:
    return "not in the file" if value is None else f"{value:g}"


def _vector(s, name) -> tuple[float, ...]:
    return tuple(s.get(f"{name}_{axis}", 0.0) for axis in "XYZ")


def accelerometer(s: dict[str, float]) -> tuple[bool, str]:
    used, bad = [], []
    for sensor in ("ACC", "ACC2", "ACC3"):
        if not s.get(f"INS_{sensor}_ID"):
            continue
        used.append(sensor)
        offsets, scale = _vector(s, f"INS_{sensor}OFFS"), _vector(s, f"INS_{sensor}SCAL")
        if not any(offsets):
            bad.append(f"INS_{sensor}OFFS is all zero")
        if not any(scale):
            bad.append(f"INS_{sensor}SCAL is all zero")
        elif not all(0.8 <= v <= 1.2 for v in scale):
            bad.append(f"INS_{sensor}SCAL is outside 0.8 to 1.2")
        elif all(v == 1 for v in scale):
            bad.append(f"INS_{sensor}SCAL is still exactly 1, so only a simple level "
                       "calibration may have been done")
    if not used:
        return False, "no accelerometer is recorded"
    return not bad, "; ".join(bad) or f"offsets and scales are set for {len(used)} sensor(s)"


def compass(s: dict[str, float]) -> tuple[bool, str]:
    if s.get("COMPASS_ENABLE") == 0:
        return False, "the compass is turned off (COMPASS_ENABLE is 0)"
    used, bad = 0, []
    for n in ("", "2", "3"):
        if not s.get(f"COMPASS_DEV_ID{n}") or not s.get(f"COMPASS_USE{n}", 1):
            continue
        used += 1
        size = math.hypot(*_vector(s, f"COMPASS_OFS{n}"))
        if size == 0:
            bad.append(f"compass {n or 1} has no offsets")
        elif size > s.get("COMPASS_OFFS_MAX", 1800):
            bad.append(f"compass {n or 1} has offsets of {size:.0f}, which is too large")
    if not used:
        return False, "no compass is found and in use"
    return not bad, "; ".join(bad) or f"offsets are set for {used} compass(es)"


def radio(s: dict[str, float]) -> tuple[bool, str]:
    bad, untouched = [], 0
    for name, default in (("ROLL", 1), ("PITCH", 2), ("THROTTLE", 3), ("YAW", 4)):
        channel = int(s.get(f"RCMAP_{name}", default))
        low, middle, high = (s.get(f"RC{channel}_{k}", 0.0) for k in ("MIN", "TRIM", "MAX"))
        untouched += (low, middle, high) == (1100, 1500, 1900)
        if low > RADIO_MIN_AT_MOST or high < RADIO_MAX_AT_LEAST or not low <= middle <= high:
            bad.append(f"RC{channel} ({name.lower()}) is {low:g} / {middle:g} / {high:g}")
    if untouched == 4:
        return False, "all four sticks still have the factory values, 1100 / 1500 / 1900"
    if untouched:
        bad.append(f"{untouched} of 4 sticks still have the factory values")
    return not bad, "; ".join(bad) or "all four sticks have their own limits"


def differences(before: dict, after: dict) -> dict[str, list[str]]:
    """Every difference, sorted by whether anybody needs to worry about it."""
    found: dict[str, list[str]] = {"settings": [], "rates": [], "by itself": []}
    for name in sorted(before.keys() | after.keys()):
        old, new = before.get(name), after.get(name)
        # A file rounds its fractions, so a tiny difference there is not a change.
        whole = None not in (old, new) and float(old).is_integer() and float(new).is_integer()
        if old == new or (None not in (old, new) and not whole
                          and math.isclose(old, new, rel_tol=1e-6)):
            continue
        group = ("rates" if RATES.match(name) else
                 "by itself" if BY_ITSELF.match(name) else "settings")
        found[group].append(f"{name}: {_show(old)} -> {_show(new)}")
    return found


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("file", type=Path)
    parser.add_argument("--compare", type=Path, metavar="LATER_FILE")
    args = parser.parse_args()
    try:
        settings = read_settings(args.file)
        later = read_settings(args.compare) if args.compare else None
    except (OSError, ValueError) as error:
        print(error)
        return 2

    if later is not None:
        found = differences(settings, later)
        print(f"{len(settings)} settings before, {len(later)} after")
        for group, title in (("settings", "SETTINGS THAT CHANGED"),
                             ("rates", "Data rates, which are not saved"),
                             ("by itself", "Changed by the flight controller itself")):
            print(f"\n{title}: {len(found[group]) or 'none'}")
            for line in found[group]:
                print(f"  {line}")
        return 1 if found["settings"] else 0

    print(f"{len(settings)} settings in {args.file.name}\n\nCompared with SOFTWARE_HANDOFF.md")
    results = compare_with_handoff(settings)
    for mark, text in results:
        print(f"  {mark:6}{text}")
    print("\nCalibration")
    for name, check in (("Accelerometer", accelerometer), ("Compass", compass), ("Radio", radio)):
        ok, why = check(settings)
        print(f"  {name:14}{'looks calibrated' if ok else 'NOT CONFIRMED'}: {why}")
    return 1 if any(mark == "WRONG" for mark, _ in results) else 0


if __name__ == "__main__":
    sys.exit(main())
