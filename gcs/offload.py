"""Offload imagery from the companion computer to the ground station.

Runs on the laptop and talks to the Pi's HTTP service. Built around the
assumption that the WiFi link is unreliable (HARDWARE.md finding 1): every
transfer can be interrupted and resumed, and re-running an offload only fetches
what is missing rather than starting again.

Uses only the standard library, so the ground station gains no dependency for
what is essentially a file copy.
"""

from __future__ import annotations

import hashlib
import http.client
import json
import os
import socket
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import deque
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

    #: The HTTP status, if the Pi answered at all.
    status: int | None = None


class _Damaged(CompanionError):
    """This file did not arrive whole, but the Pi can still be reached."""


def _error(message: str, cause: Exception) -> CompanionError:
    error = CompanionError(message)
    error.status = getattr(cause, "code", None)
    return error


def _sha256(path: Path) -> str:
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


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
    plan_error: str | None = None
    #: Triggers the log says produced no photo. Not a failed offload, but worth saying.
    missed: int = 0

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
        return not (self.failed or self.log_error or self.plan_error)

    def summary(self) -> str:
        megabytes = self.bytes_transferred / 1024**2
        parts = [f"{self.downloaded} downloaded"]
        if self.skipped:
            parts.append(f"{self.skipped} already present")
        if self.failed:
            parts.append(f"{len(self.failed)} FAILED")
        if self.log_error:
            parts.append("photo log FAILED")
        if self.plan_error:
            parts.append("survey plan FAILED")
        text = f"{', '.join(parts)} ({megabytes:.1f} MB)"
        if not self.complete:
            errors = [self.log_error, self.plan_error, *(t.error for t in self.failed)]
            text += f". {next(e for e in errors if e)}. Offload again to carry on from here"
        elif self.transfers:
            text += ", every file checked"
        if self.missed:
            text += f". The camera missed {self.missed} photos in flight"
        return text


#: How long to wait for the Pi to confirm a flight mode. It takes up to 5 s itself.
MODE_TIMEOUT_S = 8.0

#: For each Pi, its recent clock readings: (clock id, its time minus ours, when read).
_pi_clocks: dict[str, deque] = {}


def _pi_clock(base_url: str) -> tuple[str, float] | None:
    """The Pi's clock id, and what to add to our time to get its time."""
    now = time.monotonic()
    seen = [r for r in list(_pi_clocks.get(base_url, ())) if now - r[2] < 120]
    if not seen:
        return None
    current = seen[-1][0]
    # A delay on the way makes a reading too low, so the highest is the best.
    return current, max(offset for name, offset, _ in seen if name == current)


def _compare_log(log: Path, photos: list[dict]) -> tuple[str | None, int]:
    """What is wrong if the photo log and the photos do not match, and how many
    triggers it says produced no photo."""
    logged, missed = set(), 0
    for line in log.read_bytes().splitlines():
        try:
            record = json.loads(line)
            name = record["file"]
        except (ValueError, KeyError, TypeError):
            continue  # a power cut can leave half a line
        if name:
            logged.add(Path(name).name)
        else:
            missed += 1
    there = {p["name"] for p in photos}
    if lost := sorted(logged - there):
        return f"{len(lost)} photos in the log are not on the Pi, starting with {lost[0]}", missed
    if extra := sorted(there - logged):
        return (f"the photo log is cut short: {len(extra)} photos are not in it, starting with "
                f"{extra[0]}, so their positions are unknown"), missed
    return None, missed


def _session_path(session: str) -> str:
    return f"/sessions/{urllib.parse.quote(session, safe='')}"


@dataclass
class FlightResult:
    """A whole flight: one folder, or several if the Pi restarted in the air."""

    parts: list[str]
    results: list[OffloadResult]
    #: Set when the flight itself has a hole in it, however well the rest arrived.
    problem: str | None = None
    note: str | None = None

    @property
    def complete(self) -> bool:
        return self.problem is None and all(r.complete for r in self.results)

    def summary(self) -> str:
        text = f"{self.parts[0]}: " + "; ".join(r.summary() for r in self.results)
        if len(self.parts) > 1:
            text = f"One flight in {len(self.parts)} folders ({', '.join(self.parts)}): {text}"
        if self.problem:
            text = f"INCOMPLETE: {self.problem}. {text}"
        return f"{self.note}. {text}" if self.note else text


class CompanionClient:
    """HTTP client for the Pi's companion service."""

    #: Wait this long before trying a file again, for a short WiFi dropout to pass.
    retry_wait_s = 2.0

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
        except urllib.error.HTTPError as error:
            raise _error(_reason(error) or f"/preview: {error}", error) from error
        except (urllib.error.URLError, socket.timeout, OSError) as error:
            raise CompanionError(f"/preview: {error}") from error

    def health(self) -> dict:
        return self._timed(self._get_json("/health"))

    def status(self) -> dict:
        return self._timed(self._get_json("/status"))

    def _timed(self, reply: dict) -> dict:
        """Note how far the Pi's clock is from this computer's."""
        if clock := reply.get("clock"):
            now = time.monotonic()
            seen = _pi_clocks.setdefault(self.base_url, deque(maxlen=30))
            seen.append((clock["id"], clock["s"] - now, now))
        return reply

    def sessions(self) -> list[dict]:
        return self._get_json("/sessions")

    def photos(self, session: str) -> list[dict]:
        return self._get_json(f"{_session_path(session)}/photos")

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
        fence_max_altitude_m: float | None = None,
    ) -> dict:
        """Ask the companion to write a mission to the flight controller."""
        payload = json.dumps({
            "waypoints": waypoints,
            "altitude_m": altitude_m,
            "trigger_distance_m": trigger_distance_m,
            "home": home,
            "boundary": boundary,
            "ground_speed_ms": ground_speed_ms,
            "fence_max_altitude_m": fence_max_altitude_m,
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

    def set_mode(self, mode: str, press: str | None = None, ago_s: float = 0.0) -> dict:
        """Change the flight mode. The Pi refuses it if it arrives late or out of order.

        ``press`` names one press of Land or Return. Asking again with the same name,
        and how long ago it was pressed, never starts another.
        """
        pressed = time.monotonic() - ago_s
        quick = CompanionClient(self.base_url, timeout=MODE_TIMEOUT_S)
        for last_try in (False, True):
            try:
                clock = _pi_clock(self.base_url)
                if clock is None:
                    quick.health()
                    clock = _pi_clock(self.base_url)
                if clock is None:
                    raise CompanionError("the Pi's software is too old. Update it")
                name, offset = clock
                body = {"mode": mode, "clock": name, "pressed_s": pressed + offset,
                        "press": press}
                return quick._read_json(urllib.request.Request(
                    f"{self.base_url}/mode",
                    data=json.dumps(body).encode(),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                ))
            except CompanionError as error:
                if error.status == 412 and not last_try:  # the Pi's service restarted
                    _pi_clocks.pop(self.base_url, None)
                    continue
                if error.status is None and isinstance(error.__cause__, OSError):
                    raise CompanionError(
                        "no answer from the Pi, so it may or may not have been sent. "
                        "Use your RC transmitter"
                    ) from error
                raise
        raise AssertionError("not reached")

    # -- transfer ----------------------------------------------------------

    def download_session(
        self,
        session: str,
        destination_root: str | Path,
        on_progress=None,
        attempts: int = 4,
    ) -> OffloadResult:
        """Copy a flight's photos, photo log and plan to the ground station.

        Safe to re-run. Each file is downloaded under a temporary name and only gets
        its real one once its checksum matches the Pi's, so a file that is present is
        complete. Nothing is ever deleted from the Pi.
        """
        pi = _session_path(session)
        photos = self.photos(session)
        destination = self._folder_for(session, Path(destination_root))
        images_dir = destination / "images"
        images_dir.mkdir(parents=True, exist_ok=True)
        result = OffloadResult(session=session, destination=destination)

        try:
            self._fetch(f"{pi}/manifest", destination / "captures.jsonl", attempts)
        except CompanionError as error:
            if photos or error.status != 404:  # with no triggers there is no log
                result.log_error = f"photo log: {error}"
        else:
            result.log_error, result.missed = _compare_log(
                destination / "captures.jsonl", photos)
        try:
            self._fetch(f"{pi}/plan", destination / "plan.json", attempts)
        except CompanionError as error:
            if error.status != 404:  # only flights in AUTO have one
                result.plan_error = f"survey plan: {error}"

        lost = False
        for index, photo in enumerate(photos, start=1):
            transfer = PhotoTransfer(name=photo["name"], expected_bytes=int(photo["bytes"]))
            if lost:
                transfer.error = "not reached: the connection to the Pi was lost"
            else:
                lost = self._transfer_photo(pi, transfer, images_dir, attempts)
            result.transfers.append(transfer)
            if on_progress is not None:
                on_progress(index, len(photos), transfer)

        return result

    def download_flight(
        self, name: str, destination_root: str | Path, on_progress=None, on_parts=None
    ) -> FlightResult:
        """Copy every folder of a flight, and say if any of it is missing."""
        found = self._flight_sessions(name)
        parts = [s["name"] for s in found]
        if on_parts is not None:
            on_parts(parts)
        problem = None
        numbers = {s.get("part", 1) for s in found}
        missing = sorted(set(range(1, max(numbers) + 1)) - numbers)
        if missing:
            problem = (f"part {', '.join(map(str, missing))} of this flight is not on the Pi")
        elif not any(s.get("log", True) for s in found):
            problem = "there is no photo log on the Pi for this flight"
        elif found[-1].get("cut_off"):
            problem = ("recording was cut off before the drone disarmed, so later photos "
                       "may never have been taken")
        note = None
        if not name.strip():
            newest = self.sessions()[0]
            if newest["name"] not in parts:
                note = f"The newest recording, {newest['name']}, has no photos. This is the one before"
        results = [
            self.download_session(part, destination_root, on_progress=on_progress)
            for part in parts
        ]
        return FlightResult(parts, results, problem, note)

    def find_flight(self, name: str = "") -> list[str]:
        """The folders of a flight, or of the latest one if no name is given."""
        return [s["name"] for s in self._flight_sessions(name)]

    def _flight_sessions(self, name: str) -> list[dict]:
        # Newest first, by the Pi's own count: its clock can be wrong.
        sessions = self.sessions()
        name = name.strip()
        if name:
            chosen = next((s for s in sessions if s["name"] == name), None)
            if chosen is None:
                raise CompanionError(f"there is no flight called {name!r} on the Pi")
        else:
            chosen = next(
                (s for s in sessions if s["photos"] or s.get("log") or s["active"]), None
            )
            if chosen is None:
                raise CompanionError("there are no photos on the Pi")
        flight = chosen.get("flight", chosen["name"])
        parts = [s for s in sessions if s.get("flight", s["name"]) == flight]
        if any(s["active"] for s in parts):
            raise CompanionError(
                f"{chosen['name']} is still being recorded. Land and disarm first"
            )
        return sorted(parts, key=lambda s: s.get("part", 1))

    def _transfer_photo(
        self, pi: str, transfer: PhotoTransfer, images_dir: Path, attempts: int
    ) -> bool:
        """Fetch one photo. True if the Pi can no longer be reached."""
        if transfer.expected_bytes == 0:
            # Its checksum would match, but there is no photo in it.
            transfer.error = "empty file on the drone, probably from a power cut"
            return False
        name = urllib.parse.quote(transfer.name, safe="")
        try:
            self._fetch(
                f"{pi}/photos/{name}", images_dir / Path(transfer.name).name, attempts, transfer
            )
        except CompanionError as error:
            transfer.error = str(error)
            return error.status is None and not isinstance(error, _Damaged)
        return False

    def _fetch(
        self, path: str, target: Path, attempts: int, transfer: PhotoTransfer | None = None
    ) -> None:
        """Download a file, carrying on from any earlier part of it, and check it."""
        transfer = transfer or PhotoTransfer(target.name, 0)
        part = target.with_name(target.name + ".part")
        problem = CompanionError(f"{path}: not tried")
        for attempt in range(attempts):
            if attempt:
                time.sleep(self.retry_wait_s)
            try:
                want = self._get_json(f"{path}/check")
                if target.exists():
                    size = target.stat().st_size
                    if size == want["bytes"] and _sha256(target) == want["sha256"]:
                        transfer.skipped = transfer.transferred_bytes == 0
                        return
                    if size < want["bytes"] and not part.exists():
                        os.replace(target, part)  # cut short by an older version of this
                have = part.stat().st_size if part.exists() else 0
                if have > want["bytes"]:
                    part.unlink()
                    have = 0
                if have < want["bytes"]:
                    transfer.resumed = transfer.resumed or have > 0
                    transfer.transferred_bytes += self._download_file(
                        path, part, resume_from=have
                    )
                    have = part.stat().st_size
                elif not part.exists():
                    part.touch()
                if have < want["bytes"]:
                    problem = _Damaged(f"{target.name}: only {have} of {want['bytes']} bytes")
                    continue
                if have == want["bytes"] and _sha256(part) == want["sha256"]:
                    os.replace(part, target)
                    return
                part.unlink()  # the wrong bytes, so start again
                problem = _Damaged(f"{target.name}: it arrived damaged")
            except CompanionError as error:
                if error.status is not None and error.status < 500:
                    raise
                problem = error
            except OSError as error:
                raise _Damaged(f"{target.name}: could not be saved: {error}") from error
        raise problem

    def _folder_for(self, session: str, root: Path) -> Path:
        """Where this flight goes: never into another flight that has the same name.

        With no clock of its own, the Pi can give two flights the same name, for
        instance after its card is replaced.
        """
        folder, number = root / session, 1
        while not self._is_same_flight(session, folder):
            number += 1
            folder = root / f"{session}-{number}"
        return folder

    def _is_same_flight(self, session: str, folder: Path) -> bool:
        pi = _session_path(session)
        images = sorted((folder / "images").glob("*.jpg*"))[:1]
        for local in (folder / "captures.jsonl", folder / "captures.jsonl.part", *images):
            if not local.is_file() or not (size := local.stat().st_size):
                continue
            name = urllib.parse.quote(local.name.removesuffix(".part"), safe="")
            path = f"{pi}/manifest" if local.parent == folder else f"{pi}/photos/{name}"
            try:
                # The log only ever grows, and a partial photo is the start of one.
                start = self._get_json(f"{path}/check?first={size}")
            except CompanionError as error:
                if error.status != 404:
                    raise
                return False
            return start["bytes"] >= size and start["sha256"] == _sha256(local)
        return True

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
                    handle.flush()
                    os.fsync(handle.fileno())
                return written
        except (OSError, http.client.HTTPException) as error:
            raise _error(f"{path}: {error}", error) from error

    # -- plumbing ----------------------------------------------------------

    def _get_json(self, path: str):
        return self._read_json(urllib.request.Request(f"{self.base_url}{path}"))

    def _read_json(self, request: urllib.request.Request):
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                return json.loads(response.read().decode())
        except urllib.error.HTTPError as error:
            raise _error(_reason(error) or f"{request.full_url}: {error}", error) from error
        except (OSError, ValueError, http.client.HTTPException) as error:
            raise CompanionError(f"{request.full_url}: {error}") from error
