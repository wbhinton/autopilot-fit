"""Waypoints as MAVLink mission items (SYS-LNK-001)."""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any, NamedTuple

from pymavlink import mavutil

from adapters.ardupilot.sitl import HOME_LAT_DEG, HOME_LON_DEG
from core.autopilot import RigError, Waypoint
from core.geometry import Plane

mavlink = mavutil.mavlink
FRAME = mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
HOME = Plane(HOME_LAT_DEG, HOME_LON_DEG)


class Item(NamedTuple):
    lat_e7: int
    lon_e7: int
    height_m: float


def to_items(waypoints: Sequence[Waypoint]) -> list[Item]:
    """Item 0 is home: ArduPilot keeps that place for itself."""
    places = [Waypoint(0, 0, 0), *waypoints]
    items = []
    for w in places:
        lat, lon = HOME.position(w.north_m, w.east_m)
        items.append(Item(round(lat * 1e7), round(lon * 1e7), w.height_m))
    return items


def to_waypoint(message: Any) -> Waypoint:
    """A mission item from the autopilot, which must be a plain waypoint like ours."""
    if message.command != mavlink.MAV_CMD_NAV_WAYPOINT or message.frame not in (
        FRAME,
        mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
    ):
        raise RigError(f"mission item {message.seq} is not a waypoint above home: {message}")
    north, east = HOME.point(message.x / 1e7, message.y / 1e7)
    return Waypoint(north, east, message.z)
