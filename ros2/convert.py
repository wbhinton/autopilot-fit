"""From our angles and positions to those of ROS (REP 103). No ROS needed here.

ROS maps are x east, y north, z up, and a body is x forward, y left, z up. Ours,
like the autopilot's, are north, east, down and forward, right, down.
"""

from __future__ import annotations

import math
import re

from core.geometry import Plane

Quaternion = tuple[float, float, float, float]  # x, y, z, w


def orientation(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Quaternion:
    """Nose east and level is no rotation; a right bank stays a positive roll about x."""
    r = math.radians(roll_deg) / 2
    p = math.radians(-pitch_deg) / 2
    y = math.radians(90 - yaw_deg) / 2
    sr, cr, sp, cp, sy, cy = (f(a) for a in (r, p, y) for f in (math.sin, math.cos))
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def east_north(home: Plane, lat_deg: float, lon_deg: float) -> tuple[float, float]:
    point = home.point(lat_deg, lon_deg)
    return point.east_m, point.north_m


def is_name(text: str) -> bool:
    """One plain folder name: what arrives over the network must not lead elsewhere."""
    return re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", text) is not None
