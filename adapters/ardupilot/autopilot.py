"""ArduPlane in its own simulator, as the core sees it (D-003, D-008)."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace
from pathlib import Path
from types import TracebackType
from typing import Any, Self

from adapters.ardupilot.faults import FAULT_NAMES, NORMAL, fault_parameter
from adapters.ardupilot.link import Link, connect
from adapters.ardupilot.mission import to_items, to_waypoint
from adapters.ardupilot.modes import MODES
from adapters.ardupilot.onboard_log import read_log
from adapters.ardupilot.sitl import HOME_ALT_M, HOME_LAT_DEG, Sitl
from adapters.link import mavlink
from adapters.watch import Watcher, degrees
from core.autopilot import (
    CALM,
    Fault,
    Mode,
    Recording,
    RigError,
    State,
    Truth,
    Watch,
    Waypoint,
    Wind,
)

READY_TIMEOUT_S = 90.0  # the estimator needs about 25 s after a start
TAKEOFF_TIMEOUT_S = 120.0
NEAR = 0.9  # of the takeoff height


def live_truth(message: Any, t_s: float) -> Truth | None:
    if message.get_type() != "SIM_STATE":
        return None
    lat, lon = message.lat_int / 1e7, message.lon_int / 1e7
    return Truth(t_s, lat, lon, message.alt - HOME_ALT_M, *degrees(message))


class ArduPlane:
    """One flight. Use it in a ``with`` block, so that the simulator always stops."""

    jsbsim = False

    def __init__(
        self, run_dir: Path, instance: int = 0, speedup: int = 4, watch: Watch | None = None
    ) -> None:
        self._sitl = Sitl(run_dir, instance, speedup, self.jsbsim)
        try:
            self._mission: tuple[Waypoint, ...] = ()
            self._link = Link(connect(self._sitl.port), self._sitl.running)
            self._link.open()
            self._watcher = Watcher(watch, live_truth) if watch else None
            if self._watcher:
                self._link.ask_for({"SIM_STATE": 25, "GPS_RAW_INT": 5})
                self._link.on_message = self._watcher.see
        except BaseException:
            self._sitl.stop()
            raise

    def state(self) -> State:
        return self._link.state()

    def wait_until(self, t_s: float) -> None:
        self._link.wait_until(t_s)

    def set_mode(self, mode: Mode) -> None:
        self._link.set_mode(MODES[mode])

    def upload_mission(self, waypoints: Sequence[Waypoint]) -> None:
        self._wait_for_start()
        self._link.upload_mission(to_items(waypoints))
        self._mission = tuple(map(to_waypoint, self._link.download_mission()[1:]))

    def set_wind(self, wind: Wind) -> None:
        self._wait_for_start()
        self._link.set_parameter("SIM_WIND_DIR", wind.from_deg)
        self._link.set_parameter("SIM_WIND_SPD", wind.speed_ms)
        self._link.set_parameter("SIM_WIND_TURB", wind.turbulence_ms)

    def set_loiter_radius(self, radius_m: float) -> None:
        self._wait_for_start()
        self._link.set_parameter("WP_LOITER_RAD", radius_m)

    def _wait_for_start(self) -> None:
        """During its start-up ArduPlane drops things it has accepted."""
        if not self.state().armed:
            self._link.wait_for(
                lambda: self._link.ready_to_arm, "readiness to arm", READY_TIMEOUT_S
            )

    def takeoff(self, height_m: float) -> None:
        self._wait_for_start()
        self._link.set_parameter("TKOFF_ALT", height_m)
        self.set_mode(Mode.TAKEOFF)
        self._link.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self._link.wait_for(
            lambda: self.state().height_m >= NEAR * height_m, "takeoff", TAKEOFF_TIMEOUT_S
        )

    def start_fault(self, fault: Fault) -> None:
        name, value = fault_parameter(fault, HOME_LAT_DEG)
        self._link.set_parameter(name, value)
        if self._watcher:
            self._watcher.fault = FAULT_NAMES[name]

    def stop_fault(self, fault: Fault) -> None:
        name, _ = fault_parameter(fault, HOME_LAT_DEG)
        self._link.set_parameter(name, NORMAL[name])
        if self._watcher:
            self._watcher.fault = ""

    def finish(self) -> Recording:
        self.close()
        return replace(
            read_log(self._sitl.log_path()),
            link_gap_s=self._link.longest_gap_s,
            mission=self._mission,
        )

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


class ArduPlaneJsbsim(ArduPlane):
    """ArduPlane flying the FPV31 in JSBSim (D-031). Calm air only, so far."""

    jsbsim = True

    def set_wind(self, wind: Wind) -> None:
        # ArduPilot's own wind settings do not reach an outside flight model.
        if wind != CALM:
            raise RigError("no wind in JSBSim yet")
