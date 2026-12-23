"""Tests for SRTM terrain data handling."""

from __future__ import annotations

import struct
from pathlib import Path

import pytest

from gcs.companion.terrain import SRTM1_SIZE, SrtmTileCache


def _make_hgt(tmp_path: Path, lat_floor: int, lon_floor: int, elevation: int = 100) -> Path:
    """Create a minimal SRTM1 .hgt file filled with a constant elevation."""
    ns = "N" if lat_floor >= 0 else "S"
    ew = "E" if lon_floor >= 0 else "W"
    name = f"{ns}{abs(lat_floor):02d}{ew}{abs(lon_floor):03d}.hgt"
    data = struct.pack(f">{SRTM1_SIZE * SRTM1_SIZE}h", *([elevation] * (SRTM1_SIZE * SRTM1_SIZE)))
    path = tmp_path / name
    path.write_bytes(data)
    return path


class TestSrtmTileCache:
    def test_elevation_from_constant_tile(self, tmp_path):
        _make_hgt(tmp_path, 47, -122, elevation=150)
        cache = SrtmTileCache(tmp_path)
        assert cache.elevation_m(47.5, -121.5) == 150

    def test_missing_tile_returns_none(self, tmp_path):
        cache = SrtmTileCache(tmp_path)
        assert cache.elevation_m(47.5, -121.5) is None

    def test_tile_is_cached(self, tmp_path):
        _make_hgt(tmp_path, 47, -122, elevation=200)
        cache = SrtmTileCache(tmp_path)
        cache.elevation_m(47.5, -121.5)
        assert (47, -122) in cache._tiles

    def test_available_tiles(self, tmp_path):
        _make_hgt(tmp_path, 47, -122)
        _make_hgt(tmp_path, 48, -122)
        cache = SrtmTileCache(tmp_path)
        assert len(cache.available_tiles) == 2

    def test_grid_elevations_returns_blocks(self, tmp_path):
        _make_hgt(tmp_path, 47, -122, elevation=300)
        cache = SrtmTileCache(tmp_path)
        blocks = cache.grid_elevations(
            lat_deg7=int(47.5 * 1e7),
            lon_deg7=int(-121.5 * 1e7),
            grid_spacing_m=30,
            mask=0b11,
        )
        assert len(blocks) == 2
        for gridbit, elevations in blocks:
            assert len(elevations) == 4
            assert all(e == 300 for e in elevations)

    def test_grid_elevations_respects_mask(self, tmp_path):
        _make_hgt(tmp_path, 47, -122, elevation=100)
        cache = SrtmTileCache(tmp_path)
        blocks = cache.grid_elevations(
            lat_deg7=int(47.5 * 1e7),
            lon_deg7=int(-121.5 * 1e7),
            grid_spacing_m=30,
            mask=0b100,
        )
        assert len(blocks) == 1
        assert blocks[0][0] == 2
