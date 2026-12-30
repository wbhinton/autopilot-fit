"""A live, read-only copy of a flight for whoever watches it (SYS-ROS-001).

The live truth is the last one the simulator sent, up to 0.04 s old. Good enough
to look at; grading uses the onboard log (D-014).
"""

from __future__ import annotations

import math
from typing import Any

from adapters.ardupilot.sitl import HOME_ALT_M
from core.autopilot import Live, Position, State, Truth, Watch

RATES_HZ = {"SIM_STATE": 25, "GPS_RAW_INT": 5}
FIX_3D = 3


class Watcher:
    def __init__(self, watch: Watch) -> None:
        self._watch: Watch | None = watch
        self._truth: Truth | None = None
        self._gps: Position | None = None
        self.fault = ""

    def see(self, message: Any, state: State) -> None:
        match message.get_type():
            case "SIM_STATE":
                self._truth = Truth(
                    state.t_s,
                    message.lat_int / 1e7,
                    message.lon_int / 1e7,
                    message.alt - HOME_ALT_M,
                    *_degrees(message),
                )
            case "GPS_RAW_INT":
                fix = message.fix_type >= FIX_3D
                self._gps = (
                    Position(state.t_s, message.lat / 1e7, message.lon / 1e7) if fix else None
                )
            case "ATTITUDE" if self._watch is not None and self._truth is not None:
                estimate = Truth(
                    state.t_s, state.lat_deg, state.lon_deg, state.height_m, *_degrees(message)
                )
                live = Live(
                    state.t_s, str(state.mode), estimate, self._truth, self._gps, self.fault
                )
                try:
                    self._watch(live)
                except Exception:  # watching must not change a verdict (D-004)
                    self._watch = None


def _degrees(message: Any) -> tuple[float, float, float]:
    return (
        math.degrees(message.roll),
        math.degrees(message.pitch),
        math.degrees(message.yaw) % 360,
    )
