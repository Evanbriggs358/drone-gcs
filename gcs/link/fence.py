"""Geofence: keep the aircraft inside the area you drew.

An inclusion fence written to the flight controller, so the limit is enforced by
the autopilot itself rather than by anything on the ground. If the aircraft
reaches the boundary it acts on its own, with no link required.

**The fence is the polygon you drew, exactly.** A boundary usually traces
something physical — a treeline, wires, a property edge — so it is reproduced
vertex for vertex, concavities included. Fitting a convex hull around it would
fill in any notch drawn to route around an obstacle and permit flying over the
very thing that was excluded.

Room for the turn is made by holding the *flight lines* inside the boundary
(``SurveyParams.keep_inside``), not by enlarging the fence. The aircraft
decelerates and turns short of the edge, so the overshoot lands inside the
boundary rather than beyond it.

There is no way to make the fence larger than the drawing.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

from pymavlink import mavutil

from ..planning.geo import LatLon, LocalFrame

mavlink = mavutil.mavlink

#: FENCE_ACTION. 1 is RTL-or-land, the sane default: come home rather than
#: continue outside the boundary.
FENCE_ACTION_RTL = 1
#: FENCE_TYPE bit 2 enables polygon fences; bit 0 enables the altitude ceiling.
FENCE_TYPE_ALT_AND_POLYGON = 1 | 4

#: ArduPilot's fence point storage is finite. Well above any hand-drawn boundary,
#: but worth failing clearly rather than having the autopilot silently truncate.
MAX_FENCE_VERTICES = 70


@dataclass(frozen=True)
class Fence:
    """An inclusion boundary, as latitude/longitude vertices."""

    vertices: list[LatLon]
    max_altitude_m: float
    margin_m: float

    @property
    def vertex_count(self) -> int:
        return len(self.vertices)


def build_fence(polygon: list[LatLon], max_altitude_m: float) -> Fence:
    """Fence the drawn boundary exactly, vertex for vertex.

    No hull, no expansion. If the boundary was drawn around obstacles, altering
    its shape defeats the purpose — a hull would fill in the notch drawn to
    avoid a tree and then permit flying over it.

    Room for the turn comes from insetting the flight lines instead; see
    ``SurveyParams.keep_inside``.
    """
    if len(polygon) < 3:
        raise ValueError("a fence needs at least 3 vertices")

    # ArduPilot stores a bounded number of fence points.
    if len(polygon) > MAX_FENCE_VERTICES:
        raise ValueError(
            f"fence has {len(polygon)} vertices; the autopilot holds at most "
            f"{MAX_FENCE_VERTICES}. Simplify the boundary."
        )

    return Fence(
        vertices=list(polygon),
        max_altitude_m=max_altitude_m,
        margin_m=0.0,
    )


def upload_fence(link, fence: Fence, timeout: float = 30.0) -> None:
    """Write the fence to the flight controller using the mission protocol."""
    count = fence.vertex_count
    link.mav.mission_count_send(
        link.target_system, link.target_component, count, mavlink.MAV_MISSION_TYPE_FENCE
    )

    deadline = time.monotonic() + timeout
    remaining = set(range(count))

    while time.monotonic() < deadline:
        msg = link.recv_match(
            type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
            blocking=True,
            timeout=2.0,
        )
        if msg is None:
            continue
        if getattr(msg, "mission_type", mavlink.MAV_MISSION_TYPE_FENCE) != mavlink.MAV_MISSION_TYPE_FENCE:
            continue

        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavlink.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"Fence rejected by autopilot: type {msg.type}")
            if remaining:
                raise RuntimeError(f"Autopilot acked before requesting {sorted(remaining)}")
            return

        lat, lon = fence.vertices[msg.seq]
        link.mav.mission_item_int_send(
            link.target_system, link.target_component, msg.seq,
            mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            0, 1,
            float(count), 0, 0, 0,       # param1 is the vertex count
            int(lat * 1e7), int(lon * 1e7), 0.0,
            mavlink.MAV_MISSION_TYPE_FENCE,
        )
        remaining.discard(msg.seq)

    raise TimeoutError("Timed out uploading fence")


def download_fence(link, timeout: float = 30.0) -> list[LatLon]:
    """Read back the fence the flight controller is actually holding."""
    link.mav.mission_request_list_send(
        link.target_system, link.target_component, mavlink.MAV_MISSION_TYPE_FENCE
    )

    count_msg = link.recv_match(type="MISSION_COUNT", blocking=True, timeout=timeout)
    if count_msg is None:
        raise TimeoutError("No MISSION_COUNT for the fence")

    vertices: list[LatLon] = []
    deadline = time.monotonic() + timeout

    for seq in range(count_msg.count):
        link.mav.mission_request_int_send(
            link.target_system, link.target_component, seq,
            mavlink.MAV_MISSION_TYPE_FENCE,
        )
        while time.monotonic() < deadline:
            msg = link.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=2.0)
            if msg is not None and msg.seq == seq:
                vertices.append((msg.x / 1e7, msg.y / 1e7))
                break
        else:
            raise TimeoutError(f"Timed out waiting for fence vertex {seq}")

    link.mav.mission_ack_send(
        link.target_system, link.target_component,
        mavlink.MAV_MISSION_ACCEPTED, mavlink.MAV_MISSION_TYPE_FENCE,
    )
    return vertices


def diff_fence(
    sent: Fence, read_back: list[LatLon], tolerance_deg7: int = 2
) -> list[str]:
    """Compare an uploaded fence against what the autopilot stored."""
    problems: list[str] = []

    if len(read_back) != sent.vertex_count:
        problems.append(
            f"Vertex count: sent {sent.vertex_count}, autopilot has {len(read_back)}"
        )

    for index, (sent_point, stored) in enumerate(zip(sent.vertices, read_back)):
        if (
            abs(int(sent_point[0] * 1e7) - int(stored[0] * 1e7)) > tolerance_deg7
            or abs(int(sent_point[1] * 1e7) - int(stored[1] * 1e7)) > tolerance_deg7
        ):
            problems.append(
                f"Vertex {index}: sent {sent_point[0]:.7f},{sent_point[1]:.7f}, "
                f"stored {stored[0]:.7f},{stored[1]:.7f}"
            )

    return problems


def contains(fence: Fence, point: LatLon) -> bool:
    """Is a position inside the fence? Ray casting in the local frame."""
    frame = LocalFrame.centred_on(fence.vertices)
    polygon = [frame.to_local(v) for v in fence.vertices]
    x, y = frame.to_local(point)

    inside = False
    count = len(polygon)
    for i in range(count):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % count]
        if (y1 > y) != (y2 > y):
            crossing_x = x1 + (y - y1) / (y2 - y1) * (x2 - x1)
            if x < crossing_x:
                inside = not inside
    return inside
