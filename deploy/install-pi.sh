#!/usr/bin/env bash
# Set up the companion service on the Raspberry Pi (Bookworm, Camera Module 3).
#
#   bash deploy/install-pi.sh             packages, Python environment and permissions
#   bash deploy/install-pi.sh --service   the same, then start it now and at every boot
#
# Run it as the user the service should run as, not with sudo. It asks for sudo when it
# needs it. It needs the internet, so if the Pi's WiFi is its own hotspot, plug in an
# Ethernet cable first. It is safe to run again.

set -euo pipefail

say()  { printf '\n==> %s\n' "$*"; }
warn() { printf '\n!!  %s\n' "$*" >&2; }
die()  { warn "$*"; exit 1; }

service=no
case "${1:-}" in
    "") ;;
    --service) service=yes ;;
    *) die "unknown option: $1 (the only one is --service)" ;;
esac

[ "$(id -u)" -ne 0 ] || die "run this as your normal user, without sudo"
user=$(id -un)
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
for path in "$repo" "$HOME"; do
    case "$path" in
        *[!A-Za-z0-9/._-]*) die "this path has a space or symbol in it, which the service cannot use: $path" ;;
    esac
done
python3 -c 'import sys; sys.exit(sys.version_info < (3, 11))' \
    || die "Python 3.11 or newer is needed. This is $(python3 --version)"

say "System packages"
if python3 -c 'import picamera2, ensurepip' 2>/dev/null; then
    echo "already installed"
else
    sudo apt-get update
    sudo apt-get install -y python3-picamera2 python3-venv
fi

say "Python environment in $repo/.venv"
# Bookworm does not allow pip to install system-wide. The environment can see the
# system packages, because that is where picamera2 lives.
python3 -m venv --system-site-packages "$repo/.venv"
"$repo/.venv/bin/python" -m pip install -r "$repo/deploy/requirements-pi.txt"
# The same modules the service imports, without starting it or opening the camera.
(cd "$repo" && .venv/bin/python -c '
import fastapi, ifaddr, piexif, PIL, pydantic, pymavlink, serial, uvicorn, zeroconf
import picamera2
import gcs.companion.camera, gcs.companion.capture, gcs.link.mission, gcs.planning.grid
print("all Python modules load, including picamera2")')

say "Access to the serial port and camera for $user"
for group in dialout video; do
    if id -nG "$user" | tr ' ' '\n' | grep -qx "$group"; then
        echo "already in $group"
    else
        sudo usermod -aG "$group" "$user"
        echo "added to $group (log out and in again before running the service by hand)"
    fi
done
mkdir -p "$HOME/flights"

# Reported, not changed: these need a reboot and are worth understanding first.
if [ ! -e /dev/serial0 ]; then
    warn "There is no /dev/serial0. Run 'sudo raspi-config', then Interface Options, Serial
    Port: login shell OFF, serial hardware ON. Then reboot."
elif grep -qE 'console=(serial0|ttyS0|ttyAMA0)' /boot/firmware/cmdline.txt 2>/dev/null; then
    warn "A login shell is using the serial port. Run 'sudo raspi-config', then Interface
    Options, Serial Port: login shell OFF, serial hardware ON. Then reboot."
fi

# An older capture script, or a copy started by hand, would compete for the link and camera.
answers() {
    python3 -c 'import urllib.request as u; u.urlopen("http://127.0.0.1:8001/health", timeout=3)' \
        2>/dev/null
}
if ! systemctl is-active --quiet drone-companion; then
    if [ -e /dev/serial0 ] && command -v fuser >/dev/null && sudo fuser -s /dev/serial0; then
        warn "Another program is using the serial port. Stop it before going on:"
        sudo fuser -v /dev/serial0 || true
    fi
    if [ "$service" = yes ] && answers; then
        die "The companion service is already running, started by hand. Stop it with Ctrl+C,
    then run this again."
    fi
fi

if [ "$service" = no ]; then
    say "Ready. To try it by hand:"
    echo "    cd $repo && .venv/bin/python -m gcs.companion"
    echo "Then open http://<this Pi>:8001/health. When that works, stop it with Ctrl+C and run"
    echo "this script again with --service so that it starts at boot."
    exit 0
fi

say "Settings in /etc/drone-companion.env"
if [ -e /etc/drone-companion.env ]; then
    echo "kept as they are"
else
    sudo tee /etc/drone-companion.env >/dev/null <<'SETTINGS'
# Settings for the drone-gcs companion service. After a change:
#   sudo systemctl restart drone-companion      (never in flight)

# Straight to the flight controller. With mavlink-router: tcp:127.0.0.1:5760
DRONE_FC_ENDPOINT=/dev/serial0
# Must match the flight controller's SERIAL4_BAUD. If data is lost, try 460800 on both.
DRONE_FC_BAUD=921600
SETTINGS
    echo "created"
fi
if systemctl is-active --quiet mavlink-router \
    && grep -q '^DRONE_FC_ENDPOINT=/dev/' /etc/drone-companion.env; then
    warn "mavlink-router is running, and two programs cannot share the serial port. Either stop
    it (sudo systemctl disable --now mavlink-router) or set DRONE_FC_ENDPOINT to
    tcp:127.0.0.1:5760 in /etc/drone-companion.env."
fi

say "Service"
unit=/etc/systemd/system/drone-companion.service
new=$(mktemp)
trap 'rm -f "$new"' EXIT
sed -e "s|@USER@|$user|g" -e "s|@REPO@|$repo|g" -e "s|@HOME@|$HOME|g" \
    "$repo/deploy/drone-companion.service" > "$new"
if [ -e "$unit" ] && ! cmp -s "$new" "$unit"; then
    old="$unit.$(date +%Y%m%d-%H%M%S).old"
    sudo cp "$unit" "$old"
    echo "The previous version is kept as $old"
    echo "If you had changed any settings in it, copy them to /etc/drone-companion.env."
fi
sudo install -m 644 "$new" "$unit"
sudo systemctl daemon-reload
sudo systemctl enable drone-companion
sudo systemctl restart drone-companion
echo "waiting for it to answer"
# "active" is not enough: systemd says that between crashes too.
for _ in $(seq 30); do
    if answers && systemctl is-active --quiet drone-companion; then
        say "Running, and it will start at every boot. Check http://<this Pi>:8001/health"
        exit 0
    fi
    sleep 1
done
die "It is not answering. See: journalctl -u drone-companion -n 50"
