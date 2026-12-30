"""Faults as ArduPilot simulator parameters (SYS-FLT-002)."""

from __future__ import annotations

import math

from core.autopilot import GpsJump

METRES_PER_DEG = 111319.49  # ArduPilot's own scaling of latitude
NORTH, EAST = "SIM_GPS1_GLTCH_X", "SIM_GPS1_GLTCH_Y"  # both in degrees
GLITCH_PARAMETERS = (NORTH, EAST)


def jump_parameter(jump: GpsJump, lat_deg: float) -> tuple[str, float]:
    """The one parameter that makes this jump.

    A diagonal jump needs two, which would arrive one after the other, so it is refused.
    """
    if (jump.north_m == 0) == (jump.east_m == 0):
        raise ValueError(f"a GPS jump goes either north or east: {jump}")
    if jump.north_m:
        return NORTH, jump.north_m / METRES_PER_DEG
    return EAST, jump.east_m / (METRES_PER_DEG * math.cos(math.radians(lat_deg)))
