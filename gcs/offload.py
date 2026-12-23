"""Offload imagery from the companion computer to the ground station.

Runs on the laptop and talks to the Pi's HTTP service. Built around the
assumption that the WiFi link is unreliable (HARDWARE.md finding 1): every
transfer can be interrupted and resumed, and re-running an offload only fetches
what is missing rather than starting again.

Uses only the standard library, so the ground station gains no dependency for
what is essentially a file copy.
"""

from __future__ import annotations

import json
import socket
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path

#: Hostnames worth trying before asking the user for an address. The Pi is
#: normally reachable by mDNS name; a fixed IP is the fallback in the field.
DEFAULT_CANDIDATES = (
    "http://10.42.0.1:8001",  # the Pi on its own hotspot
    "http://raspberrypi.local:8001",
    "http://drone.local:8001",
    "http://192.168.4.1:8001",
)


def _reason(error: urllib.error.HTTPError) -> str | None:
    """The explanation the Pi sent with a refusal, if it sent one."""
    try:
        detail = json.loads(error.read().decode())["detail"]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return detail if isinstance(detail, str) else None


class CompanionError(RuntimeError):
    """The companion service could not be reached or returned an error."""


@dataclass
class PhotoTransfer:
    name: str
    expected_bytes: int
    transferred_bytes: int = 0
    resumed: bool = False
    skipped: bool = False
    error: str | None = None

    @property
    def ok(self) -> bool:
        return self.error is None


@dataclass
class OffloadResult:
    session: str
    destination: Path
    transfers: list[PhotoTransfer] = field(default_factory=list)
    #: Set when the photo log did not arrive. Without it nobody can tell how many
    #: photos were missed.
    log_error: str | None = None

    @property
    def downloaded(self) -> int:
        return sum(1 for t in self.transfers if t.ok and not t.skipped)

    @property
    def skipped(self) -> int:
        return sum(1 for t in self.transfers if t.skipped)

    @property
    def failed(self) -> list[PhotoTransfer]:
        return [t for t in self.transfers if not t.ok]

    @property
    def bytes_transferred(self) -> int:
        return sum(t.transferred_bytes for t in self.transfers)

    @property
    def complete(self) -> bool:
        return not self.failed and self.log_error is None

    def summary(self) -> str:
        megabytes = self.bytes_transferred / 1024**2
        parts = [f"{self.downloaded} downloaded"]
        if self.skipped:
            parts.append(f"{self.skipped} already present")
        if self.failed:
            parts.append(f"{len(self.failed)} FAILED")
        if self.log_error:
            parts.append("photo log FAILED")
        return f"{', '.join(parts)} ({megabytes:.1f} MB)"


class CompanionClient:
    """HTTP client for the Pi's companion service."""

    def __init__(self, base_url: str, timeout: float = 30.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    # -- discovery ---------------------------------------------------------

    @classmethod
    def discover(
        cls, candidates: tuple[str, ...] = DEFAULT_CANDIDATES, timeout: float = 2.0
    ) -> CompanionClient | None:
        """Find the companion on the network.

        Tries mDNS service browsing first (looks for ``_dronegcs._tcp.local.``),
        then falls back to probing well-known hostnames.
        """
        found = cls._discover_mdns(timeout=timeout)
        if found is not None:
            return found
        for url in candidates:
            client = cls(url, timeout=timeout)
            try:
                client.health()
                return cls(url)  # the short limit is only for finding it
            except CompanionError:
                continue
        return None

    @classmethod
    def _discover_mdns(cls, timeout: float = 2.0) -> CompanionClient | None:
        try:
            from zeroconf import ServiceBrowser, Zeroconf
        except ImportError:
            return None

        result: list[CompanionClient] = []
        zc = Zeroconf()

        class Listener:
            def add_service(self, zc_instance, type_, name):
                info = zc_instance.get_service_info(type_, name)
                if info is None:
                    return
                addresses = info.parsed_addresses()
                if not addresses:
                    return
                port = info.port
                url = f"http://{addresses[0]}:{port}"
                try:
                    client = cls(url, timeout=timeout)
                    client.health()
                    result.append(cls(url))
                except CompanionError:
                    pass

            def remove_service(self, *_args):
                pass

            def update_service(self, *_args):
                pass

        ServiceBrowser(zc, "_dronegcs._tcp.local.", Listener())
        import time as _time
        _time.sleep(min(timeout, 3.0))
        zc.close()
        return result[0] if result else None

    # -- api ---------------------------------------------------------------

    def preview(self) -> bytes:
        """Fetch a single camera preview frame as JPEG bytes."""
        request = urllib.request.Request(f"{self.base_url}/preview")
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                return response.read()
        except (urllib.error.URLError, socket.timeout, OSError) as error:
            raise CompanionError(f"/preview: {error}") from error

    def health(self) -> dict:
        return self._get_json("/health")

    def status(self) -> dict:
        return self._get_json("/status")

    def sessions(self) -> list[dict]:
        return self._get_json("/sessions")

    def photos(self, session: str) -> list[dict]:
        return self._get_json(f"/sessions/{session}/photos")

    def start_session(self, name: str | None = None, trigger_distance_m: float | None = None) -> dict:
        payload = json.dumps(
            {"name": name, "trigger_distance_m": trigger_distance_m}
        ).encode()
        request = urllib.request.Request(
            f"{self.base_url}/session/start",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        return self._read_json(request)

    def stop_session(self) -> dict:
        request = urllib.request.Request(f"{self.base_url}/session/stop", method="POST")
        return self._read_json(request)

    def preflight(self, plan: dict | None = None, estimated_photos: int = 0) -> dict:
        request = urllib.request.Request(
            f"{self.base_url}/preflight",
            data=json.dumps({"plan": plan, "estimated_photos": estimated_photos}).encode(),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        # Reading a long mission back over the serial link takes a while.
        return CompanionClient(self.base_url, timeout=60.0)._read_json(request)

    def upload_mission(
        self,
        waypoints: list[list[float]],
        altitude_m: float,
        trigger_distance_m: float,
        home: list[float] | None = None,
        boundary: list[list[float]] | None = None,
        ground_speed_ms: float = 8.0,
    ) -> dict:
        """Ask the companion to write a mission to the flight controller."""
        payload = json.dumps({
            "waypoints": waypoints,
            "altitude_m": altitude_m,
            "trigger_distance_m": trigger_distance_m,
            "home": home,
            "boundary": boundary,
            "ground_speed_ms": ground_speed_ms,
        }).encode()
        request = urllib.request.Request(
            f"{self.base_url}/mission/upload",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        result = self._read_json(request)
        # An older service on the Pi ignores the speed and still says "verified".
        stored = result.get("ground_speed_ms")
        if stored is None or abs(stored - ground_speed_ms) > 0.05:
            raise CompanionError(
                "the mission was stored without the planned speed; the software on the "
                "Pi is probably out of date. Do not fly this mission"
            )
        return result

    def set_mode(self, mode: str) -> dict:
        """Switch the flight controller to a different flight mode."""
        payload = json.dumps({"mode": mode}).encode()
        request = urllib.request.Request(
            f"{self.base_url}/mode",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        return self._read_json(request)

    def arm(self, force: bool = False) -> dict:
        payload = json.dumps({"arm": True, "force": force}).encode()
        request = urllib.request.Request(
            f"{self.base_url}/arm",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        return self._read_json(request)

    def disarm(self, force: bool = False) -> dict:
        payload = json.dumps({"arm": False, "force": force}).encode()
        request = urllib.request.Request(
            f"{self.base_url}/arm",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        return self._read_json(request)

    # -- transfer ----------------------------------------------------------

    def download_session(
        self,
        session: str,
        destination_root: str | Path,
        on_progress=None,
        attempts: int = 3,
    ) -> OffloadResult:
        """Copy a flight's imagery and manifest to the ground station.

        Safe to re-run: files already present at the expected size are skipped,
        and partial files resume from where they stopped.
        """
        destination = Path(destination_root) / session
        images_dir = destination / "images"
        images_dir.mkdir(parents=True, exist_ok=True)

        result = OffloadResult(session=session, destination=destination)

        for _ in range(attempts):
            try:
                self._download_file(
                    f"/sessions/{session}/manifest", destination / "captures.jsonl"
                )
                result.log_error = None
                break
            except CompanionError as error:
                # Not fatal: the images still matter. But it must be reported.
                result.log_error = str(error)

        try:
            self._download_file(f"/sessions/{session}/plan", destination / "plan.json")
        except CompanionError:
            pass  # only flights in AUTO have one, and the check works without it

        photos = self.photos(session)
        if not photos and result.log_error and "404" in result.log_error:
            result.log_error = None  # nothing was triggered, so there is no log
        for index, photo in enumerate(photos, start=1):
            transfer = self._transfer_photo(session, photo, images_dir, attempts)
            result.transfers.append(transfer)
            if on_progress is not None:
                on_progress(index, len(photos), transfer)

        return result

    def flight_parts(self, session: str) -> list[str]:
        """Every folder belonging to the same flight, in order.

        A flight is split when the companion service restarts in mid-air.
        """
        sessions = self.sessions()
        flight = {s["name"]: s.get("flight", s["name"]) for s in sessions}.get(session)
        parts = [s for s in sessions if flight and s.get("flight", s["name"]) == flight]
        return [s["name"] for s in sorted(parts, key=lambda s: s.get("part", 1))] or [session]

    def _transfer_photo(
        self, session: str, photo: dict, images_dir: Path, attempts: int
    ) -> PhotoTransfer:
        name = photo["name"]
        expected = int(photo["bytes"])
        target = images_dir / name
        transfer = PhotoTransfer(name=name, expected_bytes=expected)

        if expected == 0:
            # Matching sizes would call this complete, but there is no photo in it.
            transfer.error = "empty file on the drone, probably from a power cut"
            return transfer

        if target.exists() and target.stat().st_size == expected:
            transfer.skipped = True
            return transfer

        for attempt in range(1, attempts + 1):
            have = target.stat().st_size if target.exists() else 0
            if have > expected:
                target.unlink()  # corrupt or stale; start over
                have = 0

            try:
                written = self._download_file(
                    f"/sessions/{session}/photos/{name}", target, resume_from=have
                )
                transfer.transferred_bytes = written
                transfer.resumed = have > 0
                if target.stat().st_size == expected:
                    transfer.error = None
                    return transfer
                transfer.error = (
                    f"size mismatch: got {target.stat().st_size}, expected {expected}"
                )
            except CompanionError as error:
                transfer.error = str(error)

            if attempt == attempts:
                break

        return transfer

    def _download_file(self, path: str, target: Path, resume_from: int = 0) -> int:
        """Fetch a file, optionally resuming. Returns bytes written this call."""
        request = urllib.request.Request(f"{self.base_url}{path}")
        if resume_from:
            request.add_header("Range", f"bytes={resume_from}-")

        target.parent.mkdir(parents=True, exist_ok=True)

        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                # 206 means the server honoured the range and we may append.
                # 200 means it sent the whole file, so the partial is discarded.
                append = resume_from > 0 and response.status == 206
                mode = "ab" if append else "wb"
                written = 0
                with target.open(mode) as handle:
                    while True:
                        chunk = response.read(256 * 1024)
                        if not chunk:
                            break
                        handle.write(chunk)
                        written += len(chunk)
                return written
        except (urllib.error.URLError, socket.timeout, OSError) as error:
            raise CompanionError(f"{path}: {error}") from error

    # -- plumbing ----------------------------------------------------------

    def _get_json(self, path: str):
        return self._read_json(urllib.request.Request(f"{self.base_url}{path}"))

    def _read_json(self, request: urllib.request.Request):
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                return json.loads(response.read().decode())
        except urllib.error.HTTPError as error:
            raise CompanionError(
                _reason(error) or f"{request.full_url}: {error}"
            ) from error
        except (urllib.error.URLError, socket.timeout, OSError, ValueError) as error:
            raise CompanionError(f"{request.full_url}: {error}") from error
