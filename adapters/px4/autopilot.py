"""PX4 in its own simulator, as the core sees it (D-003, D-028)."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import replace
from pathlib import Path
from types import TracebackType
from typing import Any, Self

from adapters.link import mavlink
from adapters.px4.faults import FAULT_NAMES, NORMAL, SATELLITES, fault_parameter
from adapters.px4.link import Link, connect
from adapters.px4.modes import custom_mode
from adapters.px4.onboard_log import WIND_EAST, WIND_NORTH, angles, read_log
from adapters.px4.sitl import Sitl
from adapters.watch import Watcher
from core.autopilot import Fault, Mode, Recording, RigError, State, Truth, Watch, Waypoint, Wind

READY_TIMEOUT_S = 90.0
TAKEOFF_TIMEOUT_S = 120.0
NEAR = 0.9  # of the takeoff height


def live_truth(message: Any, t_s: float) -> Truth | None:
    if message.get_type() != "HIL_STATE_QUATERNION":
        return None
    lat, lon, height = message.lat / 1e7, message.lon / 1e7, message.alt / 1e3  # home is at 0
    return Truth(t_s, lat, lon, height, *angles(*message.attitude_quaternion))


class Px4:
    """One flight. Use it in a ``with`` block, so that the simulator always stops."""

    def __init__(
        self, run_dir: Path, instance: int = 0, speedup: int = 4, watch: Watch | None = None
    ) -> None:
        self._sitl = Sitl(run_dir, instance, speedup)
        try:
            self._sitl.wait_until_started()
            self._link = Link(connect(self._sitl.port), self._sitl.running)
            self._link.open()
            self._airborne = False
            self._waiting_wind: Wind | None = None
            self._watcher = Watcher(watch, live_truth) if watch else None
            if self._watcher:
                self._link.ask_for({"HIL_STATE_QUATERNION": 25, "GPS_RAW_INT": 5})
                self._link.on_message = self._watcher.see
        except BaseException:
            self._sitl.stop()
            raise

    def state(self) -> State:
        return self._link.state()

    def wait_until(self, t_s: float) -> None:
        self._link.wait_until(t_s)

    def set_mode(self, mode: Mode) -> None:
        self._link.set_mode(custom_mode(mode))

    def upload_mission(self, waypoints: Sequence[Waypoint]) -> None:
        raise RigError("the PX4 adapter cannot upload missions yet")

    def set_wind(self, wind: Wind) -> None:
        """At once in flight. On the ground it waits until the aircraft is up (D-030):
        the simulator would push the parked aircraft along, and PX4 then may refuse to arm.
        """
        if wind.turbulence_ms:
            raise RigError("PX4's simulator has no turbulence")
        if not self._airborne:
            self._waiting_wind = wind
            return
        come_from = math.radians(wind.from_deg)
        self._link.set_parameter(WIND_NORTH, wind.speed_ms * math.cos(come_from))
        self._link.set_parameter(WIND_EAST, wind.speed_ms * math.sin(come_from))

    def set_loiter_radius(self, radius_m: float) -> None:
        self._link.set_parameter("NAV_LOITER_RAD", radius_m)

    def takeoff(self, height_m: float) -> None:
        self._link.wait_for(lambda: self._link.ready_to_arm, "readiness to arm", READY_TIMEOUT_S)
        self._link.set_parameter("MIS_TAKEOFF_ALT", height_m)
        self.set_mode(Mode.TAKEOFF)
        self._link.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self._link.wait_for(
            lambda: self.state().height_m >= NEAR * height_m, "takeoff", TAKEOFF_TIMEOUT_S
        )
        self._airborne = True
        if self._waiting_wind is not None:
            self.set_wind(self._waiting_wind)

    def start_fault(self, fault: Fault) -> None:
        name, value = fault_parameter(fault)
        self._set(name, value)
        if self._watcher:
            self._watcher.fault = FAULT_NAMES[name]

    def stop_fault(self, fault: Fault) -> None:
        name, _ = fault_parameter(fault)
        self._set(name, NORMAL[name])
        if self._watcher:
            self._watcher.fault = ""

    def _set(self, name: str, value: float) -> None:
        if name == SATELLITES:
            self._link.set_integer(name, int(value))
        else:
            self._link.set_parameter(name, value)

    def finish(self) -> Recording:
        self.close()
        return replace(read_log(self._sitl.log_path()), link_gap_s=self._link.longest_gap_s)

    def close(self) -> None:
        self._link.close()
        self._sitl.stop()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        trace: TracebackType | None,
    ) -> None:
        self.close()
