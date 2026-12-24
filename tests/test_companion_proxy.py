"""Tests for the companion proxy endpoints in the GCS server."""

from __future__ import annotations

import importlib
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from gcs.offload import CompanionClient, CompanionError

_server_mod = importlib.import_module("gcs.server.app")
CompanionManager = _server_mod.CompanionManager

client = TestClient(_server_mod.app)


class FakeClient(CompanionClient):
    """A companion client that returns canned responses without network I/O."""

    def __init__(
        self,
        url: str = "http://fake-pi:8001",
        *,
        healthy: bool = True,
        status_data: dict | None = None,
        preflight_data: dict | None = None,
        upload_result: dict | None = None,
    ):
        super().__init__(url)
        self.healthy = healthy
        self.status_data = status_data or {
            "armed": False,
            "mode": "STABILIZE",
            "gps_fix": 3,
            "battery_v": 25.2,
        }
        self.preflight_data = preflight_data or {
            "disk_free_mb": 12000,
            "camera_ok": True,
        }
        self.upload_result = upload_result or {"accepted": True, "item_count": 5}

    def health(self) -> dict:
        if not self.healthy:
            raise CompanionError("companion unreachable")
        return {"service": "ok", "uptime_s": 42}

    def status(self) -> dict:
        if not self.healthy:
            raise CompanionError("status failed")
        return self.status_data

    def preflight(self, plan=None, estimated_photos: int = 0) -> dict:
        self.preflight_plan = plan
        if not self.healthy:
            raise CompanionError("preflight failed")
        return self.preflight_data

    def upload_mission(
        self,
        waypoints,
        altitude_m,
        trigger_distance_m,
        home=None,
        boundary=None,
        ground_speed_ms=8.0,
        fence_max_altitude_m=None,
    ) -> dict:
        if not self.healthy:
            raise CompanionError("upload failed")
        self.uploaded_speed = ground_speed_ms
        return self.upload_result

    def set_mode(self, mode: str) -> dict:
        return {"mode": mode, "confirmed": True, "current": mode, "detail": ""}


def _make_manager(
    fake_client: FakeClient | None = None,
    url: str | None = None,
    reconnecting: bool = False,
) -> CompanionManager:
    """Build a CompanionManager with controlled state (no background thread)."""
    mgr = CompanionManager()
    mgr.client = fake_client
    mgr.url = url or (fake_client.base_url if fake_client else None)
    mgr._reconnecting = reconnecting
    return mgr


@pytest.fixture(autouse=True)
def _isolate_manager(monkeypatch):
    """Replace the module-level _manager with a disconnected one for each test."""
    mgr = _make_manager()
    monkeypatch.setattr(_server_mod, "_manager", mgr)
    yield


# ---- /api/companion/connect ------------------------------------------------


class TestConnect:
    def test_connect_explicit_url(self, monkeypatch):
        fake = FakeClient("http://10.0.0.5:8001")

        def mock_connect(self, url=None):
            self.client = fake
            self.url = fake.base_url
            return fake, fake.health()

        monkeypatch.setattr(CompanionManager, "connect", mock_connect)
        r = client.post("/api/companion/connect", json={"url": "http://10.0.0.5:8001"})
        assert r.status_code == 200
        body = r.json()
        assert body["url"] == "http://10.0.0.5:8001"
        assert body["health"]["service"] == "ok"

    def test_connect_auto_discover(self, monkeypatch):
        fake = FakeClient("http://discovered:8001")

        def mock_connect(self, url=None):
            assert url is None
            self.client = fake
            self.url = fake.base_url
            return fake, fake.health()

        monkeypatch.setattr(CompanionManager, "connect", mock_connect)
        r = client.post("/api/companion/connect", json={"url": None})
        assert r.status_code == 200
        assert r.json()["url"] == "http://discovered:8001"

    def test_connect_not_found_returns_404(self, monkeypatch):
        def mock_connect(self, url=None):
            raise LookupError("companion not found on network")

        monkeypatch.setattr(CompanionManager, "connect", mock_connect)
        r = client.post("/api/companion/connect", json={"url": None})
        assert r.status_code == 404
        assert "not found" in r.json()["detail"].lower()

    def test_connect_unreachable_returns_502(self, monkeypatch):
        def mock_connect(self, url=None):
            raise CompanionError("connection refused")

        monkeypatch.setattr(CompanionManager, "connect", mock_connect)
        r = client.post("/api/companion/connect", json={"url": "http://bad:8001"})
        assert r.status_code == 502
        assert "unreachable" in r.json()["detail"].lower()


# ---- /api/companion/disconnect ---------------------------------------------


class TestDisconnect:
    def test_disconnect_clears_state(self, monkeypatch):
        fake = FakeClient()
        mgr = _make_manager(fake)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.post("/api/companion/disconnect")
        assert r.status_code == 200
        assert r.json() == {"connected": False}
        assert mgr.client is None
        assert mgr.url is None


# ---- /api/companion/status -------------------------------------------------


class TestStatus:
    def test_status_disconnected(self):
        r = client.get("/api/companion/status")
        assert r.status_code == 200
        body = r.json()
        assert body["connected"] is False
        assert "url" not in body  # no url set on a fresh manager

    def test_status_disconnected_with_url_and_reconnecting(self, monkeypatch):
        mgr = _make_manager(url="http://lost:8001", reconnecting=True)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.get("/api/companion/status")
        body = r.json()
        assert body["connected"] is False
        assert body["url"] == "http://lost:8001"
        assert body["reconnecting"] is True

    def test_status_connected(self, monkeypatch):
        fake = FakeClient("http://pi:8001")
        mgr = _make_manager(fake)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.get("/api/companion/status")
        assert r.status_code == 200
        body = r.json()
        assert body["connected"] is True
        assert body["url"] == "http://pi:8001"
        assert body["mode"] == "STABILIZE"
        assert body["gps_fix"] == 3

    def test_status_connected_but_companion_errors(self, monkeypatch):
        fake = FakeClient("http://pi:8001")
        fake.healthy = False  # next status() call will raise
        mgr = _make_manager(fake)
        mgr._reconnecting = True
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.get("/api/companion/status")
        assert r.status_code == 200
        body = r.json()
        assert body["connected"] is False
        assert "error" in body
        assert body["url"] == "http://pi:8001"
        assert body["reconnecting"] is True


# ---- /api/companion/preflight ----------------------------------------------


PLAN = {"waypoints": [[47.6, -122.3], [47.601, -122.3]], "altitude_m": 40,
        "trigger_distance_m": 12, "ground_speed_ms": 6.5, "home": [47.6, -122.3]}


class TestPreflight:
    def test_preflight_not_connected_returns_503(self):
        r = client.post("/api/companion/preflight", json={"plan": PLAN, "estimated_photos": 50})
        assert r.status_code == 503

    def test_preflight_connected(self, monkeypatch):
        fake = FakeClient()
        mgr = _make_manager(fake)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.post("/api/companion/preflight", json={"plan": PLAN, "estimated_photos": 50})
        assert r.status_code == 200
        body = r.json()
        assert body["disk_free_mb"] == 12000
        assert body["camera_ok"] is True
        assert fake.preflight_plan["ground_speed_ms"] == 6.5
        assert len(fake.preflight_plan["waypoints"]) == 2

    def test_preflight_companion_error_returns_502(self, monkeypatch):
        fake = FakeClient()
        fake.healthy = False
        mgr = _make_manager(fake)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.post("/api/companion/preflight", json={"plan": PLAN, "estimated_photos": 20})
        assert r.status_code == 502


# ---- /api/companion/mission ------------------------------------------------

# ---- flight modes and arming -----------------------------------------------


def test_a_mode_change_does_not_wait_for_a_reconnect(monkeypatch):
    """One missed health check must not stop Land from being sent."""
    sent = []
    monkeypatch.setattr(_server_mod, "_manager", _make_manager(None, "http://pi:8001", True))
    monkeypatch.setattr(CompanionClient, "set_mode", lambda self, *order: sent.append(
        (self.base_url, *order)) or {"mode": order[0], "confirmed": True})
    body = {"mode": "LAND", "press": "abc", "ago_s": 4.5}
    assert client.post("/api/companion/mode", json=body).json()["confirmed"]
    assert sent == [("http://pi:8001", "LAND", "abc", 4.5)]


@pytest.mark.parametrize("from_pi, to_page", [(409, 409), (412, 502), (502, 502), (None, 502)])
def test_only_a_decision_by_the_pi_ends_a_land(monkeypatch, from_pi, to_page):
    def refuse(self, *_):
        error = CompanionError("no")
        error.status = from_pi
        raise error

    monkeypatch.setattr(_server_mod, "_manager", _make_manager(FakeClient(), "http://pi:8001"))
    monkeypatch.setattr(FakeClient, "set_mode", refuse)
    assert client.post("/api/companion/mode", json={"mode": "LAND"}).status_code == to_page


def test_a_mode_change_needs_a_companion():
    assert client.post("/api/companion/mode", json={"mode": "LAND"}).status_code == 503


@pytest.mark.parametrize("arm", [True, False])
def test_there_is_no_way_to_arm_or_disarm(monkeypatch, arm):
    monkeypatch.setattr(_server_mod, "_manager", _make_manager(FakeClient()))
    reply = client.post("/api/companion/arm", json={"arm": arm, "force": True})
    assert reply.status_code in (404, 405)
    assert not hasattr(CompanionClient, "arm") and not hasattr(CompanionClient, "disarm")
    static = Path(_server_mod.STATIC_DIR)
    for page in ("index.html", "fly.js"):
        text = (static / page).read_text(encoding="utf-8").lower()
        assert "btn-fc-arm" not in text and "disarm" not in text


MISSION_BODY = {
    "waypoints": [[47.6, -122.3], [47.601, -122.3], [47.601, -122.299]],
    "altitude_m": 80.0,
    "trigger_distance_m": 15.0,
    "home": [47.6, -122.3],
    "boundary": [[47.599, -122.301], [47.599, -122.298], [47.602, -122.298], [47.602, -122.301]],
}


class TestMission:
    def test_mission_not_connected_returns_503(self):
        r = client.post("/api/companion/mission", json=MISSION_BODY)
        assert r.status_code == 503

    def test_mission_upload_success(self, monkeypatch):
        fake = FakeClient(upload_result={"accepted": True, "item_count": 3})
        mgr = _make_manager(fake)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.post("/api/companion/mission", json=MISSION_BODY)
        assert r.status_code == 200
        body = r.json()
        assert body["accepted"] is True
        assert body["item_count"] == 3

    def test_mission_upload_companion_error_returns_502(self, monkeypatch):
        fake = FakeClient()
        fake.healthy = False
        mgr = _make_manager(fake)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.post("/api/companion/mission", json=MISSION_BODY)
        assert r.status_code == 502

    def test_mission_upload_minimal_body(self, monkeypatch):
        """Mission with only the required fields (no home, no boundary)."""
        fake = FakeClient(upload_result={"accepted": True, "item_count": 2})
        mgr = _make_manager(fake)
        monkeypatch.setattr(_server_mod, "_manager", mgr)

        r = client.post("/api/companion/mission", json={
            "waypoints": [[47.6, -122.3], [47.601, -122.3]],
            "altitude_m": 50.0,
            "trigger_distance_m": 10.0,
        })
        assert r.status_code == 200
        assert r.json()["accepted"] is True

    def test_the_reason_for_a_refused_upload_reaches_the_page(self, monkeypatch):
        fake = FakeClient()
        monkeypatch.setattr(_server_mod, "_manager", _make_manager(fake))

        def refuse(*_):
            raise CompanionError("Nothing was uploaded: the drone is armed")

        monkeypatch.setattr(fake, "upload_mission", refuse)
        r = client.post("/api/companion/mission", json=MISSION_BODY)
        assert r.status_code == 502
        assert r.json()["detail"] == "Nothing was uploaded: the drone is armed"

    def test_planned_speed_reaches_the_companion(self, monkeypatch):
        fake = FakeClient()
        monkeypatch.setattr(_server_mod, "_manager", _make_manager(fake))
        r = client.post("/api/companion/mission", json={**MISSION_BODY, "ground_speed_ms": 5.5})
        assert r.status_code == 200
        assert fake.uploaded_speed == 5.5
