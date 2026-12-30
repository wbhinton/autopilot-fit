"""Faults as PX4 simulator parameters (SYS-FLT-002, D-028)."""

from __future__ import annotations

from core.autopilot import GPS_JUMP, Fault, GpsJump, RigError

NORTH, EAST = "SENS_GPS1_OFFX", "SENS_GPS1_OFFY"  # metres
NORMAL = {NORTH: 0.0, EAST: 0.001}  # one of them must not be zero, or the receiver is gone
SMALLEST_M = 0.1  # a larger offset is a jump
FAULT_NAMES = {NORTH: GPS_JUMP, EAST: GPS_JUMP}


def fault_parameter(fault: Fault) -> tuple[str, float]:
    """The one parameter, and its value, that makes this fault. ``NORMAL`` ends it."""
    if not isinstance(fault, GpsJump):
        raise RigError(f"the PX4 adapter cannot inject {fault} yet")
    if (fault.north_m == 0) == (fault.east_m == 0):
        raise ValueError(f"a GPS jump goes either north or east: {fault}")
    return (NORTH, fault.north_m) if fault.north_m else (EAST, fault.east_m)
