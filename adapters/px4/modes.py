"""PX4's modes in the core's terms. MAVLink and the onboard log number them differently."""

from __future__ import annotations

from core.autopilot import Mode

AUTO = 4  # the main mode of all of these
SUB_MODES = {Mode.TAKEOFF: 2, Mode.LOITER: 3, Mode.MISSION: 4, Mode.RETURN: 5, Mode.CRUISE: 19}
NAV_STATES = {17: Mode.TAKEOFF, 4: Mode.LOITER, 3: Mode.MISSION, 5: Mode.RETURN, 7: Mode.CRUISE}
# CRUISE is Guided Course: it holds course, height and speed without any stick.


def custom_mode(mode: Mode) -> int:
    return SUB_MODES[mode] << 24 | AUTO << 16


_NAMES = {custom_mode(mode): mode.value for mode in SUB_MODES}


def mode_name(number: int) -> str:
    return _NAMES.get(number, f"PX4 mode {number >> 16 & 0xFF}.{number >> 24}")


def nav_state_name(number: int) -> str:
    mode = NAV_STATES.get(number)
    return mode.value if mode else f"PX4 state {number}"
