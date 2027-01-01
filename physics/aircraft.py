"""One aircraft flown by JSBSim, in SI units (D-031).

Make a new one for each flight: JSBSim does not return to exactly the same state
when it is reset inside a process.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import jsbsim

ROOT = Path(__file__).resolve().parent.parent
RATE_HZ = 400
SETTLE_S = 3.0  # on its wheels, before the flight begins
FT = 0.3048
KT = 1852 / 3600
Vector = tuple[float, float, float]


class PhysicsError(Exception):
    """The model left the range where it means anything."""


@dataclass(frozen=True, slots=True)
class Controls:
    """What the aircraft's servos and motor are told, as they move and not as they are wired."""

    elevon_left: float = 0.0  # -1 to 1, trailing edge up positive
    elevon_right: float = 0.0
    motor: float = 0.0  # 0 to 1


@dataclass(frozen=True, slots=True)
class Motion:
    t_s: float
    position_m: Vector  # north, east and down from where it stood at the start
    velocity_ms: Vector  # north, east, down
    attitude_rad: Vector  # roll, pitch, true heading
    rates_rad_s: Vector  # about the body's axes: forward, right, down
    accel_ms2: Vector  # what an accelerometer feels: 0, 0, -9.8 at rest
    airspeed_ms: float  # calibrated


class Aircraft:
    def __init__(
        self, lat_deg: float, lon_deg: float, alt_m: float, heading_deg: float, name: str = "fpv31"
    ) -> None:
        self._fdm = fdm = jsbsim.FGFDMExec(str(ROOT))
        fdm.set_debug_level(0)
        if not fdm.load_model(name):
            raise PhysicsError(f"JSBSim cannot load {name}")
        fdm.set_dt(1 / RATE_HZ)
        start = {
            "lat-geod-deg": lat_deg,
            "long-gc-deg": lon_deg,
            "psi-true-deg": heading_deg,
            "terrain-elevation-ft": alt_m / FT,
            "h-agl-ft": 0.13 / FT,
        }
        for key, value in start.items():
            fdm[f"ic/{key}"] = value
        if not fdm.run_ic():
            raise PhysicsError("JSBSim refuses the start")
        for _ in range(round(SETTLE_S * RATE_HZ)):
            fdm.run()
        self._rest_m = self._height_m()
        self._north_m = self._east_m = 0.0
        self._steps = 0

    def step(self, controls: Controls) -> Motion:
        fdm = self._fdm
        fdm["fcs/elevon-left-cmd"] = min(max(controls.elevon_left, -1.0), 1.0)
        fdm["fcs/elevon-right-cmd"] = min(max(controls.elevon_right, -1.0), 1.0)
        fdm["fcs/motor-cmd"] = min(max(controls.motor, 0.0), 1.0)
        before = self._velocity_ms()
        fdm.run()
        after = self._velocity_ms()
        # The sum of the velocity, so that the autopilot sees two things that agree. Its own
        # sphere for latitude differs from JSBSim's ellipsoid by up to 0.7 %.
        self._north_m += (before[0] + after[0]) / 2 / RATE_HZ
        self._east_m += (before[1] + after[1]) / 2 / RATE_HZ
        self._steps += 1
        return self.motion()

    def motion(self) -> Motion:
        fdm = self._fdm
        rates = (fdm["velocities/p-rad_sec"], fdm["velocities/q-rad_sec"],
                 fdm["velocities/r-rad_sec"])  # fmt: skip
        accel = tuple(fdm[f"accelerations/a-pilot-{axis}-ft_sec2"] * FT for axis in "xyz")
        motion = Motion(
            t_s=self._steps / RATE_HZ,
            position_m=(self._north_m, self._east_m, self._rest_m - self._height_m()),
            velocity_ms=self._velocity_ms(),
            attitude_rad=(fdm["attitude/phi-rad"], fdm["attitude/theta-rad"],
                          fdm["attitude/psi-rad"]),
            rates_rad_s=rates,
            accel_ms2=(accel[0], accel[1], accel[2]),
            airspeed_ms=fdm["velocities/vc-kts"] * KT,
        )  # fmt: skip
        numbers = (*motion.position_m, *motion.velocity_ms, *motion.attitude_rad, *rates, *accel)
        if not all(map(math.isfinite, numbers)):
            raise PhysicsError(f"not a number at {motion.t_s:.2f} s")
        return motion

    def _height_m(self) -> float:
        return float(self._fdm["position/h-agl-ft"]) * FT

    def _velocity_ms(self) -> Vector:
        fdm = self._fdm
        return (fdm["velocities/v-north-fps"] * FT, fdm["velocities/v-east-fps"] * FT,
                fdm["velocities/v-down-fps"] * FT)  # fmt: skip
