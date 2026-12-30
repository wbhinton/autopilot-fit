"""Fly a scenario on any autopilot, and grade the recording."""

from __future__ import annotations

from core.autopilot import CALM, Autopilot, Fault, GpsLoss, Mode, Recording, RigError, Wind
from core.geometry import Circle, Plane, Point, fit_circle
from core.grade import (
    CruiseLimits,
    GpsLossCase,
    Grade,
    JumpCase,
    MissionCase,
    RcLossCase,
    Verdict,
    bearing_off_deg,
    grade_cruise,
    grade_gps_loss,
    grade_jump,
    grade_mission,
    grade_rc_loss,
)
from core.scenario import Scenario
from core.wind import wrong_wind

WIND_S = 20.0  # measured this long; a change needs WIND_CHANGE_S to come through
WIND_CHANGE_S = 15.0
MIN_WIND_S = 5.0
SPARE_S = 1.0  # flown past the last graded moment
STEP_S = 0.04
FIT_STEP_S = 0.5
SEARCH_S = 120.0  # to reach the starting point: several laps


def fly(autopilot: Autopilot, scenario: Scenario, start_bearing_deg: float | None) -> Recording:
    if scenario.wind != CALM:
        autopilot.set_wind(scenario.wind)
    if isinstance(scenario.test, GpsLossCase | JumpCase | RcLossCase):
        autopilot.set_loiter_radius(scenario.test.loiter_radius_m)
    if isinstance(scenario.test, MissionCase):
        autopilot.upload_mission(scenario.test.waypoints)
    autopilot.takeoff(scenario.takeoff_height_m)
    match scenario.test:
        case CruiseLimits(duration_s=duration_s):
            autopilot.set_mode(Mode.CRUISE)
            _wait(autopilot, scenario.settle_s + duration_s + SPARE_S)
        case MissionCase(limits=mission_limits):
            _wait(autopilot, scenario.settle_s)
            autopilot.set_mode(Mode.MISSION)
            _wait(autopilot, mission_limits.complete_s + SPARE_S)
        case RcLossCase(loss=loss, limits=rc_limits):
            autopilot.set_mode(Mode.CRUISE)
            _wait(autopilot, scenario.settle_s)
            autopilot.start_fault(loss)  # for good
            _wait(autopilot, rc_limits.watch_s + SPARE_S)
        case JumpCase(before_s=before_s, jump=fault, duration_s=duration_s, limits=limits):
            _loiter(autopilot, scenario.settle_s, before_s, start_bearing_deg)
            _fault(autopilot, fault, duration_s)
            _wait(autopilot, limits.after_s + SPARE_S)
        case GpsLossCase(before_s=before_s, duration_s=duration_s, limits=loss_limits):
            _loiter(autopilot, scenario.settle_s, before_s, start_bearing_deg)
            _fault(autopilot, GpsLoss(), duration_s, scenario.test.wind_at_loss)
            _wait(autopilot, loss_limits.after_s + SPARE_S)
    return autopilot.finish()


def grade(recording: Recording, scenario: Scenario, start_bearing_deg: float | None) -> Grade:
    result = _grade(recording, scenario, start_bearing_deg)
    if result.verdict not in (Verdict.PASS, Verdict.FAIL):
        return result
    for wind, start, stop in _winds(recording, scenario):
        until = _airborne_until(recording, scenario, start, stop)
        if until - start >= MIN_WIND_S:
            why = wrong_wind(recording, wind, start, until)
        else:  # a crash stays a FAIL (D-017)
            why = "" if result.verdict is Verdict.FAIL else "too little flight to measure the wind"
        if why:
            return Grade(Verdict.INVALID, why)
    return result


def _grade(recording: Recording, scenario: Scenario, start_bearing_deg: float | None) -> Grade:
    match scenario.test:
        case CruiseLimits():
            return grade_cruise(recording, scenario.test)
        case MissionCase():
            return grade_mission(recording, scenario.test)
        case RcLossCase():
            return grade_rc_loss(recording, scenario.test)
        case GpsLossCase():
            return grade_gps_loss(recording, scenario.test, start_bearing_deg)
        case JumpCase():
            return grade_jump(recording, scenario.test, start_bearing_deg)


def _winds(recording: Recording, scenario: Scenario) -> list[tuple[Wind, float, float]]:
    """Each wind asked for, and when to measure it: before the fault, and after a change."""
    test = scenario.test
    if not recording.faults:
        high = 0.8 * scenario.takeoff_height_m
        start = next((t.t_s for t in recording.truth if t.height_m >= high), 0.0)
        return [(scenario.wind, start, start + WIND_S)]
    start = recording.faults[0].start_s
    winds = [(scenario.wind, start - WIND_S, start)]
    if isinstance(test, GpsLossCase) and test.wind_at_loss is not None:
        winds.append((test.wind_at_loss, start + WIND_CHANGE_S, start + test.duration_s))
    return winds


def _airborne_until(recording: Recording, scenario: Scenario, start: float, stop: float) -> float:
    low = scenario.takeoff_height_m / 2
    end = min(stop, recording.truth[-1].t_s)
    down = (t.t_s for t in recording.truth if start <= t.t_s <= end and t.height_m < low)
    return next(down, end)


def _wait(autopilot: Autopilot, seconds: float) -> None:
    autopilot.wait_until(autopilot.state().t_s + seconds)


def _loiter(
    autopilot: Autopilot, settle_s: float, before_s: float, start_bearing_deg: float | None
) -> None:
    autopilot.set_mode(Mode.LOITER)
    _wait(autopilot, settle_s)
    if start_bearing_deg is not None:
        _wait_for_bearing(autopilot, before_s, start_bearing_deg)


def _fault(autopilot: Autopilot, fault: Fault, duration_s: float, wind: Wind | None = None) -> None:
    start = autopilot.state().t_s
    autopilot.start_fault(fault)
    if wind is not None:
        autopilot.set_wind(wind)
    autopilot.wait_until(start + duration_s)
    autopilot.stop_fault(fault)


def _wait_for_bearing(autopilot: Autopilot, before_s: float, bearing_deg: float) -> None:
    """Find the circle being flown, then wait for the aircraft to pass this bearing.

    Uses the autopilot's own position, which is good until the jump. The grader
    checks the starting point against truth.
    """
    first = autopilot.state()
    plane = Plane(first.lat_deg, first.lon_deg)

    def here() -> Point:
        state = autopilot.state()
        return plane.point(state.lat_deg, state.lon_deg)

    points = []
    while autopilot.state().t_s < first.t_s + before_s:
        points.append(here())
        _wait(autopilot, FIT_STEP_S)
    circle: Circle | None = fit_circle(points)
    if circle is None:
        raise RigError("no circle to start the jump from")
    end = autopilot.state().t_s + SEARCH_S
    last = bearing_off_deg(circle.bearing_deg(here()), bearing_deg)
    while autopilot.state().t_s < end:
        _wait(autopilot, STEP_S)
        off = bearing_off_deg(circle.bearing_deg(here()), bearing_deg)
        if abs(off) < 90 and (off >= 0) != (last >= 0):
            return
        last = off
    raise RigError(f"never passed {bearing_deg:.0f} deg on the circle")
