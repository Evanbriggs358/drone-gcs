"""Tests for mDNS discovery."""

from __future__ import annotations

import pytest

from gcs.offload import CompanionClient, CompanionError


class TestMdnsDiscovery:
    def test_mdns_returns_none_without_zeroconf(self, monkeypatch):
        """When zeroconf isn't installed, _discover_mdns returns None gracefully."""
        import builtins
        real_import = builtins.__import__

        def fake_import(name, *args, **kwargs):
            if name == "zeroconf":
                raise ImportError("no zeroconf")
            return real_import(name, *args, **kwargs)

        monkeypatch.setattr(builtins, "__import__", fake_import)
        assert CompanionClient._discover_mdns(timeout=0.1) is None

    def test_discover_tries_mdns_first(self, monkeypatch):
        """If mDNS finds something, the probe list is never tried."""
        fake_client = CompanionClient("http://mdns-found:8001")

        monkeypatch.setattr(
            CompanionClient, "_discover_mdns",
            classmethod(lambda cls, **kw: fake_client),
        )

        probed = []
        original_health = CompanionClient.health

        def tracking_health(self):
            probed.append(self.base_url)
            raise CompanionError("should not be called")

        result = CompanionClient.discover(
            candidates=("http://should-not-probe:8001",),
        )
        assert result is fake_client
        assert "http://should-not-probe:8001" not in probed

    def test_discover_falls_back_when_mdns_fails(self, monkeypatch):
        monkeypatch.setattr(
            CompanionClient, "_discover_mdns",
            classmethod(lambda cls, **kw: None),
        )

        class WorkingClient(CompanionClient):
            def health(self):
                return {"service": "ok"}

        monkeypatch.setattr("gcs.offload.CompanionClient", WorkingClient)
        result = WorkingClient.discover(
            candidates=("http://fallback:8001",),
        )
        assert result is not None
        assert result.base_url == "http://fallback:8001"
