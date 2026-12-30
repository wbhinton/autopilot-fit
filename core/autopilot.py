"""What the core knows about an autopilot. Adapters implement it (SYS-LNK-003).

Times are seconds of simulation time and share one zero per flight, live and
in the recording (SYS-LNK-004, D-014).
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol


class RigError(Exception):
    """The rig failed, not the autopilot: the run is an ERROR (SYS-GRD-003)."""


class LinkSilentError(RigError):
    """Nothing heard from the autopilot for too long: the run is INVALID (SYS-LNK-002)."""


class Mode(StrEnum):
    TAKEOFF = "takeoff"
    LOITER = "loiter"
    CRUISE = "cruise"
    MISSION = "mission"
    RETURN = "return"  # flies home and stays there


@dataclass(frozen=True, slots=True)
class GpsJump:
    """The GPS position steps sideways while the fault is on. Truth is untouched."""

    north_m: float = 0.0
    east_m: float = 0.0


class RcSignal(StrEnum):
    """What a receiver does when it loses its transmitter."""

    NO_PULSES = "no-pulses"
    LOW_THROTTLE = "low-throttle"  # its failsafe preset


@dataclass(frozen=True, slots=True)
class RcLoss:
    """The RC link is lost while the fault is on."""

    signal: RcSignal


@dataclass(frozen=True, slots=True)
class GpsLoss:
    """The GPS receiver has no fix while the fault is on."""


Fault = GpsJump | GpsLoss | RcLoss
GPS_JUMP, GPS_LOSS, RC_LOSS = "gps-jump", "gps-loss", "rc-loss"  # their names in a recording


@dataclass(frozen=True, slots=True)
class Wind:
    speed_ms: float
    from_deg: float
    turbulence_ms: float  # standard deviation of the random part


CALM = Wind(0.0, 0.0, 0.0)


@dataclass(frozen=True, slots=True)
class Waypoint:
    """A place in the air, from home."""

    north_m: float
    east_m: float
    height_m: float


@dataclass(frozen=True, slots=True)
class State:
    """The autopilot's own view, live. Never graded (SYS-GRD-001)."""

    t_s: float
    mode: str  # a ``Mode`` value, or the autopilot's own name
    armed: bool
    height_m: float  # above home
    lat_deg: float
    lon_deg: float


@dataclass(frozen=True, slots=True)
class Truth:
    t_s: float
    lat_deg: float
    lon_deg: float
    height_m: float  # above the point where the aircraft was armed
    roll_deg: float
    pitch_deg: float
    yaw_deg: float


@dataclass(frozen=True, slots=True)
class Position:
    t_s: float
    lat_deg: float
    lon_deg: float


@dataclass(frozen=True, slots=True)
class Airspeed:
    t_s: float
    ms: float


@dataclass(frozen=True, slots=True)
class Event:
    t_s: float
    text: str


@dataclass(frozen=True, slots=True)
class Flag:
    """A state that begins at ``t_s``."""

    t_s: float
    on: bool


@dataclass(frozen=True, slots=True)
class FaultInterval:
    name: str
    start_s: float
    end_s: float | None  # None: still on when the recording ends


@dataclass(frozen=True, slots=True)
class Recording:
    """One flight, from arming on. Truth beside the autopilot's view (SYS-GRD-002)."""

    version: str
    parameters: dict[str, float]  # as they were when the log began
    roll_limit_deg: float  # configured in the autopilot
    min_airspeed_ms: float  # configured in the autopilot
    rc_timeout_s: float  # configured: RC silence before it is a failsafe
    return_timeout_s: float  # configured: RC loss before the return home
    truth: tuple[Truth, ...]
    true_airspeed: tuple[Airspeed, ...]
    raw_gps: tuple[Position, ...]  # the receiver's fixes; none while it has no fix
    gps_in_use: tuple[Flag, ...]  # changes in whether the estimator says it uses GPS
    estimate: tuple[Position, ...]  # where the autopilot believes it is
    modes: tuple[Event, ...]  # a ``Mode`` value, or the autopilot's own name
    messages: tuple[Event, ...]
    rc_failsafes_s: tuple[float, ...]  # when the autopilot reported the RC link lost
    faults: tuple[FaultInterval, ...]
    link_gap_s: float = 0.0  # longest silence on the live link, on the host clock
    mission: tuple[Waypoint, ...] = ()  # as read back from the autopilot


@dataclass(frozen=True, slots=True)
class Live:
    """A moment of a flight, to look at only. Nothing is graded from it."""

    t_s: float
    mode: str
    estimate: Truth  # what the autopilot believes
    truth: Truth
    raw_gps: Position | None  # None while the receiver has no fix
    fault: str  # empty when none is on


Watch = Callable[[Live], None]


class Autopilot(Protocol):
    """One simulated flight."""

    def state(self) -> State: ...

    def wait_until(self, t_s: float) -> None: ...

    def takeoff(self, height_m: float) -> None:
        """Arm, take off and return when the aircraft is near ``height_m``."""

    def upload_mission(self, waypoints: Sequence[Waypoint]) -> None:
        """Replace the mission, and read it back into the recording."""

    def set_wind(self, wind: Wind) -> None:
        """At once, before the takeoff or in flight."""

    def set_loiter_radius(self, radius_m: float) -> None: ...

    def set_mode(self, mode: Mode) -> None: ...

    def start_fault(self, fault: Fault) -> None: ...

    def stop_fault(self, fault: Fault) -> None: ...

    def finish(self) -> Recording:
        """End the simulation and return what it recorded."""
