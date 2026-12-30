"""Faults as PX4 simulator parameters (SYS-FLT-002, D-028)."""

from __future__ import annotations

from core.autopilot import GPS_JUMP, GPS_LOSS, Fault, GpsJump, GpsLoss, RigError

NORTH, EAST = "SENS_GPS1_OFFX", "SENS_GPS1_OFFY"  # metres
SATELLITES = "SIM_GPS_USED"  # an integer; below 4 no receiver has a fix
NORMAL = {NORTH: 0.0, EAST: 0.001, SATELLITES: 10}  # without any offset one receiver is gone
SMALLEST_CHANGE = 0.1  # from normal: more than that is a fault
FAULT_NAMES = {NORTH: GPS_JUMP, EAST: GPS_JUMP, SATELLITES: GPS_LOSS}


def fault_parameter(fault: Fault) -> tuple[str, float]:
    """The one parameter, and its value, that makes this fault. ``NORMAL`` ends it."""
    match fault:
        case GpsLoss():
            return SATELLITES, 0
        case GpsJump(north_m=north, east_m=east):
            if (north == 0) == (east == 0):
                raise ValueError(f"a GPS jump goes either north or east: {fault}")
            return (NORTH, north) if north else (EAST, east)
        case _:
            raise RigError(f"the PX4 adapter cannot inject {fault} yet")


def is_on(name: str, value: float) -> bool:
    return abs(value - NORMAL[name]) > SMALLEST_CHANGE
