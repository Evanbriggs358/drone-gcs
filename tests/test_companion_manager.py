"""Tests for the CompanionManager auto-reconnect logic."""

from __future__ import annotations

import importlib

import pytest

_server_mod = importlib.import_module("gcs.server.app")
CompanionManager = _server_mod.CompanionManager

from gcs.offload import CompanionClient, CompanionError


class FakeClient(CompanionClient):
    """A client that can be made to fail on demand."""

    def __init__(self, url="http://fake:8001", *, healthy=True):
        super().__init__(url)
        self.healthy = healthy
        self.health_calls = 0

    def health(self):
        self.health_calls += 1
        if not self.healthy:
            raise CompanionError("fake down")
        return {"service": "ok"}


class TestCompanionManager:
    def test_connect_stores_client(self, monkeypatch):
        fake = FakeClient()
        monkeypatch.setattr(_server_mod, "CompanionClient", lambda url, **kw: fake)
        mgr = CompanionManager()
        client, health = mgr.connect("http://fake:8001")
        assert client is fake
        assert health["service"] == "ok"
        assert mgr.client is fake
        assert mgr.url == "http://fake:8001"
        mgr.stop_reconnect()

    def test_disconnect_clears_state(self, monkeypatch):
        fake = FakeClient()
        monkeypatch.setattr(_server_mod, "CompanionClient", lambda url, **kw: fake)
        mgr = CompanionManager()
        mgr.connect("http://fake:8001")
        mgr.disconnect()
        assert mgr.client is None
        assert mgr.url is None
        assert not mgr.is_reconnecting

    def test_reconnect_flag_set_on_failure(self):
        mgr = CompanionManager()
        mgr.RECONNECT_INTERVAL = 0.1
        mgr.url = "http://fake:8001"
        mgr.client = None
        mgr._reconnecting = True
        assert mgr.is_reconnecting

    def test_discover_not_found_raises(self, monkeypatch):
        monkeypatch.setattr(CompanionClient, "discover", staticmethod(lambda: None))
        mgr = CompanionManager()
        with pytest.raises(LookupError):
            mgr.connect(None)


class TestDiscoverFallback:
    def test_probe_candidates(self, monkeypatch):
        probed = []

        class ProbeClient(CompanionClient):
            def health(self):
                probed.append(self.base_url)
                if self.base_url == "http://drone.local:8001":
                    return {"service": "ok"}
                raise CompanionError("nope")

        monkeypatch.setattr(CompanionClient, "_discover_mdns", classmethod(lambda cls, **kw: None))
        result = ProbeClient.discover(
            candidates=(
                "http://bad.local:8001",
                "http://drone.local:8001",
                "http://also-bad.local:8001",
            )
        )
        assert result is not None
        assert result.base_url == "http://drone.local:8001"
        assert "http://also-bad.local:8001" not in probed
