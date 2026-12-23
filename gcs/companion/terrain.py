"""SRTM terrain data server for ArduPilot terrain following.

When TERRAIN_ENABLE=1 the flight controller requests elevation data via
TERRAIN_REQUEST messages. Normally a desktop GCS (Mission Planner) responds
with TERRAIN_DATA. Since our companion computer is the only MAVLink peer,
it serves the data itself from cached SRTM .hgt tiles.

SRTM1 tiles are 3601x3601 signed-16-bit big-endian arrays covering one
degree of latitude and longitude at ~30 m resolution. Each file is ~25 MB.
"""

from __future__ import annotations

import logging
import os
import struct
from pathlib import Path

log = logging.getLogger(__name__)

SRTM_DIR = Path(os.environ.get("DRONE_SRTM_DIR", Path.home() / "srtm"))

SRTM1_SIZE = 3601
SRTM3_SIZE = 1201
VOID = -32768


class SrtmTileCache:
    """Reads and caches SRTM .hgt tiles from a local directory."""

    def __init__(self, tile_dir: Path | None = None) -> None:
        self._dir = tile_dir or SRTM_DIR
        self._tiles: dict[tuple[int, int], memoryview | None] = {}

    def _tile_name(self, lat_floor: int, lon_floor: int) -> str:
        ns = "N" if lat_floor >= 0 else "S"
        ew = "E" if lon_floor >= 0 else "W"
        return f"{ns}{abs(lat_floor):02d}{ew}{abs(lon_floor):03d}.hgt"

    def _load_tile(self, lat_floor: int, lon_floor: int) -> memoryview | None:
        key = (lat_floor, lon_floor)
        if key in self._tiles:
            return self._tiles[key]

        path = self._dir / self._tile_name(lat_floor, lon_floor)
        if not path.is_file():
            self._tiles[key] = None
            return None

        data = path.read_bytes()
        self._tiles[key] = memoryview(data)
        log.info("loaded SRTM tile %s (%d bytes)", path.name, len(data))
        return self._tiles[key]

    def _tile_size(self, data: memoryview) -> int:
        byte_count = len(data)
        if byte_count == SRTM1_SIZE * SRTM1_SIZE * 2:
            return SRTM1_SIZE
        if byte_count == SRTM3_SIZE * SRTM3_SIZE * 2:
            return SRTM3_SIZE
        return SRTM1_SIZE

    def elevation_m(self, lat: float, lon: float) -> int | None:
        """Look up terrain elevation at a point. Returns metres or None."""
        lat_floor = int(lat) if lat >= 0 else int(lat) - 1
        lon_floor = int(lon) if lon >= 0 else int(lon) - 1

        tile = self._load_tile(lat_floor, lon_floor)
        if tile is None:
            return None

        size = self._tile_size(tile)
        frac_lat = lat - lat_floor
        frac_lon = lon - lon_floor

        row = int((1.0 - frac_lat) * (size - 1))
        col = int(frac_lon * (size - 1))
        row = max(0, min(size - 1, row))
        col = max(0, min(size - 1, col))

        offset = (row * size + col) * 2
        if offset + 2 > len(tile):
            return None

        value = struct.unpack_from(">h", tile, offset)[0]
        if value == VOID:
            return None
        return value

    def grid_elevations(
        self, lat_deg7: int, lon_deg7: int, grid_spacing_m: int, mask: int
    ) -> list[tuple[int, list[int]]]:
        """Return terrain data blocks for a TERRAIN_REQUEST.

        The FC requests a 4x4 super-grid, each cell a 4x1 strip of elevations.
        The mask has up to 64 bits, one per strip. Each TERRAIN_DATA message
        carries one strip (gridbit index + 4 elevations).
        """
        base_lat = lat_deg7 / 1e7
        base_lon = lon_deg7 / 1e7

        m_per_deg_lat = 111320.0
        m_per_deg_lon = 111320.0 * _cos_deg(base_lat)
        if m_per_deg_lon < 1.0:
            m_per_deg_lon = 1.0

        spacing_lat = grid_spacing_m / m_per_deg_lat
        spacing_lon = grid_spacing_m / m_per_deg_lon

        blocks: list[tuple[int, list[int]]] = []

        for gridbit in range(64):
            if not (mask & (1 << gridbit)):
                continue

            grid_y = gridbit // 8
            grid_x = gridbit % 8

            lat = base_lat + grid_y * spacing_lat * 4
            lon = base_lon + grid_x * spacing_lon

            elevations: list[int] = []
            for i in range(4):
                elev = self.elevation_m(lat + i * spacing_lat, lon)
                elevations.append(elev if elev is not None else 0)

            blocks.append((gridbit, elevations))

        return blocks

    @property
    def available_tiles(self) -> list[str]:
        if not self._dir.is_dir():
            return []
        return sorted(f.name for f in self._dir.glob("*.hgt"))


def handle_terrain_request(msg, tile_cache: SrtmTileCache, link) -> None:
    """Respond to a TERRAIN_REQUEST with TERRAIN_DATA messages."""
    blocks = tile_cache.grid_elevations(
        msg.lat, msg.lon, msg.grid_spacing, msg.mask
    )

    for gridbit, elevations in blocks:
        link.mav.terrain_data_send(
            msg.lat,
            msg.lon,
            msg.grid_spacing,
            gridbit,
            elevations,
        )


def _cos_deg(deg: float) -> float:
    import math
    return math.cos(math.radians(deg))
