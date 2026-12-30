"""Faults as ArduPilot simulator parameters (SYS-FLT-002)."""

from __future__ import annotations

import math

from core.autopilot import GPS_JUMP, GPS_LOSS, RC_LOSS, Fault, GpsJump, RcLoss, RcSignal

METRES_PER_DEG = 111319.49  # ArduPilot's own scaling of latitude
NORTH, EAST = "SIM_GPS1_GLTCH_X", "SIM_GPS1_GLTCH_Y"  # both in degrees
RC_FAIL = "SIM_RC_FAIL"
GPS_ENABLE = "SIM_GPS1_ENABLE"
RC_FAIL_VALUES = {RcSignal.NO_PULSES: 1.0, RcSignal.LOW_THROTTLE: 2.0}
FAULT_NAMES = {NORTH: GPS_JUMP, EAST: GPS_JUMP, RC_FAIL: RC_LOSS, GPS_ENABLE: GPS_LOSS}
# With any other value the fault is on.
NORMAL = {NORTH: 0.0, EAST: 0.0, RC_FAIL: 0.0, GPS_ENABLE: 1.0}


def fault_parameter(fault: Fault, lat_deg: float) -> tuple[str, float]:
    """The one parameter, and its value, that makes this fault. ``NORMAL`` ends it."""
    if isinstance(fault, GpsJump):
        return jump_parameter(fault, lat_deg)
    if isinstance(fault, RcLoss):
        return RC_FAIL, RC_FAIL_VALUES[fault.signal]
    return GPS_ENABLE, 0.0


def jump_parameter(jump: GpsJump, lat_deg: float) -> tuple[str, float]:
    """The one parameter that makes this jump.

    A diagonal jump needs two, which would arrive one after the other, so it is refused.
    """
    if (jump.north_m == 0) == (jump.east_m == 0):
        raise ValueError(f"a GPS jump goes either north or east: {jump}")
    if jump.north_m:
        return NORTH, jump.north_m / METRES_PER_DEG
    return EAST, jump.east_m / (METRES_PER_DEG * math.cos(math.radians(lat_deg)))
