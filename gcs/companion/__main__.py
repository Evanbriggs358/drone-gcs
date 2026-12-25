"""Run the companion service.

On the Raspberry Pi this is started by systemd at boot — see
deploy/drone-companion.service. Run it directly for testing:

    python -m gcs.companion

Environment:
    DRONE_FC_ENDPOINT   serial device or MAVLink URL (default /dev/serial0)
    DRONE_FC_BAUD       serial baud rate (default 921600)
    DRONE_PHOTO_ROOT    where flights are stored (default ~/flights)
    DRONE_FAKE_CAMERA   set to 1 to run without a real camera
    DRONE_WATCH_ONLY    set to 1 to ask for readings and refuse everything else
    DRONE_BATTERY_CELLS cells in the battery (default 6)
    DRONE_CRASH_LOG     where a crash is written (default ~/crash-logs/companion.txt)
    DRONE_SIMULATOR     set to 1 when the flight controller is a simulator
"""

from __future__ import annotations

import argparse
import logging

import uvicorn


def main() -> None:
    parser = argparse.ArgumentParser()
    # Binds to all interfaces by default: the ground station connects over WiFi,
    # so localhost-only would make the service useless.
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8001)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

    from . import crash_log

    crash_log.start()  # before the camera and MAVLink libraries are loaded

    from .service import FC_ENDPOINT, PHOTO_ROOT, USE_FAKE_CAMERA, WATCH_ONLY

    print(f"Flight controller : {FC_ENDPOINT}")
    print(f"Photo storage     : {PHOTO_ROOT}")
    print(f"Camera            : {'FAKE (testing only)' if USE_FAKE_CAMERA else 'Pi Camera Module 3'}")
    if WATCH_ONLY:
        print("WATCH ONLY        : asks for readings, and refuses everything else")
    print(f"Listening on      : http://{args.host}:{args.port}")

    uvicorn.run(
        "gcs.companion.service:app",
        host=args.host,
        port=args.port,
        log_level="warning",
        # A laptop that went out of range mid-download must not hold up the shutdown,
        # which is when the photos still in memory are saved.
        timeout_graceful_shutdown=5,
    )


if __name__ == "__main__":
    main()
