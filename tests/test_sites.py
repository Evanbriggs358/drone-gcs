"""Tests for survey site persistence."""

from __future__ import annotations

import importlib
import sys

import pytest
from fastapi.testclient import TestClient

_server_mod = importlib.import_module("gcs.server.app")
client = TestClient(_server_mod.app)

TRIANGLE = [[47.605, -122.335], [47.605, -122.330], [47.609, -122.330]]


@pytest.fixture(autouse=True)
def _clean_sites(tmp_path, monkeypatch):
    """Redirect sites to a temp dir so tests don't pollute real storage."""
    test_dir = tmp_path / "_sites"
    monkeypatch.setattr(_server_mod, "SITES_DIR", test_dir)
    yield


def save(name="north-field", **overrides):
    body = {
        "name": name,
        "polygon": TRIANGLE,
        "altitude_m": 80.0,
        "ground_speed_ms": 8.0,
        **overrides,
    }
    return client.post("/api/sites", json=body)


class TestSitePersistence:
    def test_list_empty(self):
        assert client.get("/api/sites").json() == []

    def test_save_and_list(self):
        r = save()
        assert r.status_code == 200
        assert r.json()["name"] == "north-field"

        sites = client.get("/api/sites").json()
        assert len(sites) == 1
        assert sites[0]["name"] == "north-field"
        assert sites[0]["altitude_m"] == 80.0

    def test_save_preserves_all_parameters(self):
        save(
            name="full-params",
            front_overlap=0.8,
            side_overlap=0.6,
            heading_deg=45.0,
            auto_heading=True,
            pattern="crosshatch",
            keep_inside=False,
            all_up_weight_kg=2.1,
            measured_hover_min=18.5,
        )
        site = client.get("/api/sites").json()[0]
        assert site["front_overlap"] == 0.8
        assert site["side_overlap"] == 0.6
        assert site["heading_deg"] == 45.0
        assert site["auto_heading"] is True
        assert site["pattern"] == "crosshatch"
        assert site["keep_inside"] is False
        assert site["all_up_weight_kg"] == 2.1
        assert site["measured_hover_min"] == 18.5

    def test_overwrite_existing_site(self):
        save(altitude_m=80.0)
        save(altitude_m=100.0)
        sites = client.get("/api/sites").json()
        assert len(sites) == 1
        assert sites[0]["altitude_m"] == 100.0

    def test_multiple_sites(self):
        save(name="field-a")
        save(name="field-b")
        sites = client.get("/api/sites").json()
        names = {s["name"] for s in sites}
        assert names == {"field-a", "field-b"}

    def test_delete_site(self):
        save(name="doomed")
        r = client.delete("/api/sites/doomed")
        assert r.status_code == 200
        assert client.get("/api/sites").json() == []

    def test_delete_nonexistent(self):
        r = client.delete("/api/sites/nope")
        assert r.status_code == 404

    def test_reject_short_name(self):
        r = save(name="x")
        assert r.status_code == 422

    def test_reject_too_few_vertices(self):
        r = save(polygon=[[47.6, -122.3], [47.6, -122.2]])
        assert r.status_code == 422


def test_a_similar_name_does_not_replace_another_flight():
    """Both would be kept in the same file."""
    assert save("North Field").status_code == 200
    assert save("north-field", altitude_m=30).status_code == 409
    assert client.get("/api/sites").json()[0]["altitude_m"] == 80
    assert save("North Field", altitude_m=30).status_code == 200


# -- reconstruction ------------------------------------------------------------


def test_reconstruction_says_when_docker_is_not_running(tmp_path, monkeypatch):
    monkeypatch.setattr(_server_mod, "DATA_ROOT", tmp_path)
    (tmp_path / "flight" / "images").mkdir(parents=True)
    monkeypatch.setattr(_server_mod, "docker_problem", lambda: "Docker Desktop is not running")
    reply = client.post("/api/reconstruct", json={"project": "flight"})
    assert reply.status_code == 503 and "not running" in reply.json()["detail"]


@pytest.mark.parametrize("name", ["..", "../other", "", "flight/images"])
def test_reconstruction_stays_inside_the_data_folder(tmp_path, monkeypatch, name):
    monkeypatch.setattr(_server_mod, "DATA_ROOT", tmp_path / "data")
    for folder in ("images", "data/images", "other/images", "data/flight/images/images"):
        (tmp_path / folder).mkdir(parents=True)
    assert client.post("/api/reconstruct", json={"project": name}).status_code == 400
