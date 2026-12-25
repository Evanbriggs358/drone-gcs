"""Watch the running service's link to the flight controller, and judge it.

For the second link test in LINK_TEST_PLAN.md. Runs on the Pi, next to a service that
was started with DRONE_WATCH_ONLY=1. It only reads the service's own status page.

    python tools/watch_link.py --minutes 5
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.request

import _path  # noqa: F401

from gcs.link.streams import TELEMETRY_RATES_HZ

MOST_LOST = 0.01  # 1% of messages, damaged or missing
LEAST_OF_RATE = 0.9
#: Before this the service is still finding the flight controller and asking for readings.
SETTLE_S = 10


def judge(start: dict, end: dict, seconds: float) -> tuple[list[str], list[str]]:
    """(the report, the problems) from the first and last status."""
    a, b = start["link_quality"], end["link_quality"]
    got = {k: n - a["received"].get(k, 0) for k, n in b["received"].items()}
    total = sum(got.values())
    damaged, missing = b["damaged"] - a["damaged"], b["missing"] - a["missing"]
    problems = []

    report = [f"{'Reading':22}{'asked/s':>8}{'got/s':>8}"]
    for name, rate in TELEMETRY_RATES_HZ.items():
        actual = got.get(name, 0) / seconds
        report.append(f"{name:22}{rate:8.1f}{actual:8.2f}")
        if actual < rate * LEAST_OF_RATE:
            problems.append(f"{name} came {actual:.2f} times a second, not {rate:g}")
    # A damaged message is usually counted as missing too, so these are not added up.
    share = max(damaged, missing) / max(total + missing, 1)
    report += [f"Messages {total}, damaged {damaged}, missing {missing} ({share:.2%})",
               f"Sent     {end['watch_only']['sent']}", f"Blocked  {end['watch_only']['blocked']}"]
    if share > MOST_LOST:
        problems.append(f"{share:.1%} of messages were damaged or missing")
    if b["connections"] != a["connections"] or not end["link"]["connected"]:
        problems.append("the connection dropped")
    if end["watch_only"]["blocked"]:
        problems.append("something tried to do more than ask for readings (it was blocked)")
    return report, problems


def fetch(url: str) -> dict:
    with urllib.request.urlopen(f"{url}/status", timeout=5) as reply:
        return json.load(reply)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--minutes", type=float, default=5)
    parser.add_argument("--url", default="http://127.0.0.1:8001")
    args = parser.parse_args()

    status = fetch(args.url)
    if not status.get("watch_only"):
        print("Not started: the service can change the flight controller. "
              "Start it with DRONE_WATCH_ONLY=1.")
        return 2
    print(f"Waiting {SETTLE_S} s for readings to start", flush=True)
    time.sleep(SETTLE_S)
    first, began = fetch(args.url), time.monotonic()
    shown = 0
    while True:
        last, seconds = fetch(args.url), time.monotonic() - began
        if last["vehicle"]["armed"]:
            print("\nSTOP: it says it is ARMED. Unplug the flight controller's USB now.")
            return 2
        if seconds >= args.minutes * 60:
            break
        if seconds // 30 > shown:
            shown = seconds // 30
            q = last["link_quality"]
            print(f"  {seconds:.0f} s: {sum(q['received'].values())} messages, "
                  f"{q['damaged']} damaged, {q['missing']} missing", flush=True)
        time.sleep(1)
    report, problems = judge(first, last, seconds)
    print("\n" + "\n".join(report))
    print("\nNOT A PASS: " + "; ".join(problems) if problems else "\nPASS")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
