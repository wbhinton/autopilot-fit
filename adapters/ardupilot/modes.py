"""ArduPlane's mode numbers in the core's terms."""

from __future__ import annotations

from pymavlink import mavutil

from core.autopilot import Mode

MODES = {Mode.TAKEOFF: 13, Mode.LOITER: 12, Mode.CRUISE: 7, Mode.MISSION: 10, Mode.RETURN: 11}
_NAMES = {number: mode.value for mode, number in MODES.items()}


def mode_name(number: int) -> str:
    """The core's name if it has one, else ArduPilot's."""
    return _NAMES.get(number) or mavutil.mode_mapping_apm.get(number, str(number))
