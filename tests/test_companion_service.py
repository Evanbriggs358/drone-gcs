"""Companion service HTTP endpoint tests.

Uses importlib to import the service module, avoiding the name collision
between the module attribute ``app`` and the FastAPI instance ``app`` that
breaks ``monkeypatch.setattr("gcs.companion.service.app", ...)``.
"""

from __future__ import annotations

import importlib
from dataclasses import dataclass
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from gcs.companion.camera import Photo
from gcs.companion.capture import PhotoQueue
from gcs.link.counter import LinkCounter

_svc = importlib.import_module("gcs.companion.service")


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

@dataclass
class _FakeLinkStatus:
    connected: bool = False
    endpoint: str = "fake:serial"
    last_message_s: float | None = None
    messages_received: int = 0
    error: str | None = None


class _FakeWorker:
    """Minimal stand-in for CaptureWorker, enough for the HTTP layer."""

    def __init__(self, camera, photo_root: Path):
        from gcs.companion.camera_guard import GuardedCamera

        self.camera = camera
        self.guard = GuardedCamera(camera, lambda: camera)
        self.link_status = _FakeLinkStatus()
        self.link_quality = LinkCounter()
        self.watch_only = None
        self.vehicle = _make_vehicle()
        self.session = None
        self.last_session = None
        self.service = None
        self._photo_root = photo_root
        self.photos = PhotoQueue()

        from gcs.companion.terrain import SrtmTileCache
        self.terrain = SrtmTileCache(photo_root / "_srtm")

    aircraft = "unknown"
    throttle = "unknown"
    urgent = None
    power_off = {"state": "unknown", "detail": ""}

    def is_recording(self, session):
        return session is not None and session is self.session

    def preview_blocked_because(self):
        return None

    def begin_session(self, name, trigger_distance_m):
        from gcs.companion.capture import CaptureSession

        session = CaptureSession(self.camera, self._photo_root, name=name)
        self.session = session
        return session

    def end_session(self, wait_s=0.0):
        finished, self.session, self.service = self.session, None, None
        return finished


def _make_vehicle():
    from gcs.link.state import VehicleState

    return VehicleState()


class _FakeCamera:
    """Even lighter than camera.FakeCamera -- no PIL dependency."""

    def capture(self):
        return Photo(b"\xff\xd8fake-jpeg-data")

    def close(self):
        pass


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture()
def service(tmp_path, monkeypatch):
    """Patch PHOTO_ROOT and worker, then yield a TestClient."""
    photo_root = tmp_path / "flights"
    photo_root.mkdir()

    monkeypatch.setattr(_svc, "PHOTO_ROOT", photo_root)
    monkeypatch.setattr(_svc, "USE_FAKE_CAMERA", True)
    monkeypatch.setattr(_svc, "FC_ENDPOINT", "tcp:127.0.0.1:5760")

    fake_worker = _FakeWorker(_FakeCamera(), photo_root)
    monkeypatch.setattr(_svc, "worker", fake_worker)

    client = TestClient(_svc.app, raise_server_exceptions=False)
    return client, fake_worker, photo_root


def _make_session_dir(photo_root: Path, name: str, n_photos: int = 0):
    """Create the on-disk layout a real CaptureSession would leave."""
    session_dir = photo_root / name
    images_dir = session_dir / "images"
    images_dir.mkdir(parents=True)
    for i in range(1, n_photos + 1):
        (images_dir / f"IMG_{i:04d}.jpg").write_bytes(b"\xff\xd8fake")
    return session_dir


# ---------------------------------------------------------------------------
# /health
# ---------------------------------------------------------------------------

class TestHealth:
    def test_returns_expected_structure(self, service):
        client, worker, _ = service
        r = client.get("/health")
        assert r.status_code == 200
        data = r.json()
        assert data["service"] == "ok"
        assert "camera" in data
        assert isinstance(data["camera_is_fake"], bool)
        assert "free_disk_gb" in data
        assert "total_disk_gb" in data
        assert "link" in data
        assert isinstance(data["link"], dict)

    def test_link_status_reflects_worker(self, service):
        client, worker, _ = service
        worker.link_status.connected = True
        worker.link_status.messages_received = 42
        data = client.get("/health").json()
        assert data["link"]["connected"] is True
        assert data["link"]["messages_received"] == 42

    def test_reports_simulated_when_fake_camera(self, service):
        client, _, _ = service
        data = client.get("/health").json()
        assert data["simulated"] is True
        assert data["simulated_reasons"]

    def test_capturing_reflects_active_session(self, service):
        client, worker, photo_root = service
        assert client.get("/health").json()["capturing"] is False
        worker.begin_session("test-flight", None)
        assert client.get("/health").json()["capturing"] is True


# ---------------------------------------------------------------------------
# /status
# ---------------------------------------------------------------------------

class TestStatus:
    def test_returns_vehicle_state(self, service):
        client, _, _ = service
        data = client.get("/status").json()
        assert "vehicle" in data
        v = data["vehicle"]
        for key in ("armed", "mode", "lat", "lon", "gps_fix", "satellites"):
            assert key in v, f"missing vehicle key: {key}"

    def test_session_none_when_idle(self, service):
        client, _, _ = service
        assert client.get("/status").json()["session"] is None

    def test_session_present_when_active(self, service):
        client, worker, _ = service
        worker.begin_session("active-flight", None)
        session_data = client.get("/status").json()["session"]
        assert session_data is not None
        assert session_data["name"] == "active-flight"
        assert session_data["captured"] == 0
        assert session_data["triggers"] == 0


# ---------------------------------------------------------------------------
# /session/start and /session/stop
# ---------------------------------------------------------------------------

class TestSessionStartStop:
    def test_start_creates_session(self, service):
        client, worker, photo_root = service
        r = client.post("/session/start", json={"name": "my-flight"})
        assert r.status_code == 200
        data = r.json()
        assert data["name"] == "my-flight"
        assert (photo_root / "my-flight" / "images").is_dir()
        assert worker.session is not None

    def test_start_without_name_auto_generates(self, service):
        client, _, _ = service
        r = client.post("/session/start", json={})
        assert r.status_code == 200
        assert r.json()["name"]  # non-empty

    def test_stop_returns_stats(self, service):
        client, _, _ = service
        client.post("/session/start", json={"name": "to-stop"})
        r = client.post("/session/stop")
        assert r.status_code == 200
        data = r.json()
        assert data["name"] == "to-stop"
        assert "captured" in data
        assert "failed" in data

    def test_stop_without_session_returns_409(self, service):
        client, _, _ = service
        r = client.post("/session/stop")
        assert r.status_code == 409


# ---------------------------------------------------------------------------
# /sessions
# ---------------------------------------------------------------------------

class TestListSessions:
    def test_empty_when_no_sessions(self, service):
        client, _, _ = service
        assert client.get("/sessions").json() == []

    def test_lists_existing_sessions(self, service):
        client, _, photo_root = service
        _make_session_dir(photo_root, "flight-a", n_photos=3)
        _make_session_dir(photo_root, "flight-b", n_photos=1)
        data = client.get("/sessions").json()
        names = [s["name"] for s in data]
        assert "flight-a" in names
        assert "flight-b" in names

    def test_session_reports_photo_count(self, service):
        client, _, photo_root = service
        _make_session_dir(photo_root, "counted", n_photos=5)
        sessions = client.get("/sessions").json()
        match = [s for s in sessions if s["name"] == "counted"]
        assert match[0]["photos"] == 5


# ---------------------------------------------------------------------------
# /sessions/{name}/photos
# ---------------------------------------------------------------------------

class TestListPhotos:
    def test_lists_jpegs(self, service):
        client, _, photo_root = service
        _make_session_dir(photo_root, "with-photos", n_photos=3)
        data = client.get("/sessions/with-photos/photos").json()
        assert len(data) == 3
        assert all("name" in p and "bytes" in p for p in data)

    def test_empty_for_session_with_no_images_dir(self, service):
        client, _, photo_root = service
        (photo_root / "empty-session").mkdir()
        data = client.get("/sessions/empty-session/photos").json()
        assert data == []


# ---------------------------------------------------------------------------
# /sessions/{name}/photos/{filename}, and arming
# ---------------------------------------------------------------------------

class TestGetPhoto:
    def test_serves_file(self, service):
        client, _, photo_root = service
        _make_session_dir(photo_root, "serve-test", n_photos=1)
        r = client.get("/sessions/serve-test/photos/IMG_0001.jpg")
        assert r.status_code == 200
        assert b"fake" in r.content

    def test_404_for_missing_photo(self, service):
        client, _, photo_root = service
        _make_session_dir(photo_root, "serve-test")
        r = client.get("/sessions/serve-test/photos/nope.jpg")
        assert r.status_code == 404

    def test_404_for_missing_session(self, service):
        client, _, _ = service
        r = client.get("/sessions/nonexistent/photos/IMG_0001.jpg")
        assert r.status_code == 404


# ---------------------------------------------------------------------------
# /sessions/{name}/manifest
# ---------------------------------------------------------------------------

class TestGetManifest:
    def test_serves_manifest_file(self, service):
        client, _, photo_root = service
        session_dir = _make_session_dir(photo_root, "with-manifest")
        (session_dir / "captures.jsonl").write_text(
            '{"seq":1,"file":"IMG_0001.jpg"}\n', encoding="utf-8"
        )
        r = client.get("/sessions/with-manifest/manifest")
        assert r.status_code == 200
        assert "captures" in r.text or "seq" in r.text

    def test_404_when_no_manifest(self, service):
        client, _, photo_root = service
        _make_session_dir(photo_root, "no-manifest")
        r = client.get("/sessions/no-manifest/manifest")
        assert r.status_code == 404


# ---------------------------------------------------------------------------
# Path traversal protection
# ---------------------------------------------------------------------------

class TestPathTraversal:
    @pytest.mark.parametrize("name", [
        "..",
        "../etc",
        "..\\windows",
        "ok/../../etc",
    ])
    def test_session_name_traversal_is_rejected(self, name, service):
        client, _, _ = service
        r = client.get(f"/sessions/{name}/photos")
        assert r.status_code in (400, 404, 422)

    def test_photo_filename_traversal_is_rejected(self, service):
        client, _, photo_root = service
        _make_session_dir(photo_root, "safe-session", n_photos=1)
        r = client.get("/sessions/safe-session/photos/../../service.py")
        assert r.status_code in (400, 404, 422)
