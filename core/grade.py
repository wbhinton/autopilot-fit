"""Grade a recording against a test case's limits (SYS-GRD-001, SYS-GRD-003).

| Verdict | Meaning |
| --- | --- |
| PASS | the test took place and every limit was kept |
| FAIL | the test took place and the autopilot broke a limit |
| INVALID | the test did not take place as written, so it says nothing |
| ERROR | the rig failed |

INVALID comes before FAIL, with one exception: a limit broken before the
recording stopped early is still a FAIL. Otherwise a crash that ends the
recording would hide itself.

Only truth is judged. The autopilot's estimate is reported as a fact.
"""

from __future__ import annotations

import bisect
import math
from collections.abc import Iterable, Sequence
from dataclasses import astuple, dataclass, field
from enum import StrEnum
from itertools import pairwise
from typing import NamedTuple

from core.autopilot import (
    GPS_JUMP,
    GPS_LOSS,
    RC_LOSS,
    GpsJump,
    LinkSilentError,
    Mode,
    Position,
    RcLoss,
    Recording,
    RigError,
    Truth,
    Waypoint,
    Wind,
)
from core.geometry import Circle, Plane, Point, fit_circle


class Verdict(StrEnum):
    PASS = "PASS"
    FAIL = "FAIL"
    INVALID = "INVALID"
    ERROR = "ERROR"


@dataclass(frozen=True, slots=True)
class Check:
    name: str
    value: float
    limit: float
    passed: bool
    upper: bool  # the limit is a maximum

    @classmethod
    def at_most(cls, name: str, value: float, limit: float) -> Check:
        return cls(name, value, limit, value <= limit, True)

    @classmethod
    def at_least(cls, name: str, value: float, limit: float) -> Check:
        return cls(name, value, limit, value >= limit, False)


@dataclass(frozen=True, slots=True)
class Grade:
    verdict: Verdict
    reason: str = ""
    checks: tuple[Check, ...] = ()
    facts: dict[str, float] = field(default_factory=dict)  # recorded, not judged


class _InvalidError(Exception):
    """The test did not take place as written."""


@dataclass(frozen=True, slots=True)
class JumpLimits:
    """TC-202 (D-012, D-013, D-016)."""

    distance_m: float
    bank_margin_deg: float  # over the configured roll limit (guess)
    floor_m: float
    after_s: float  # graded this long past the end of the jump


@dataclass(frozen=True, slots=True)
class JumpCase:
    """TC-202: the jump, how long it lasts, and the limits."""

    loiter_radius_m: float  # as set in the autopilot; the circle flown is a little wider
    before_s: float  # of steady loiter before the jump: about a lap, or more
    jump: GpsJump
    duration_s: float
    limits: JumpLimits


@dataclass(frozen=True, slots=True)
class CruiseLimits:
    """TC-000."""

    duration_s: float
    link_gap_s: float  # host clock (guess)
    bank_deg: float
    estimate_error_m: float  # (guess)


@dataclass(frozen=True, slots=True)
class RcLossLimits:
    """TC-101 (D-020). Times are from the loss."""

    report_margin_s: float  # over the configured RC timeout
    return_margin_s: float  # over the configured time to the return home
    arrive_s: float
    arrive_radius_m: float  # around home; from arrive_s on it must be inside
    bank_margin_deg: float  # over the configured roll limit
    floor_m: float
    watch_s: float


@dataclass(frozen=True, slots=True)
class RcLossCase:
    loiter_radius_m: float  # around home
    loss: RcLoss
    limits: RcLossLimits


@dataclass(frozen=True, slots=True)
class GpsLossLimits:
    """TC-201 (D-021)."""

    noticed_s: float  # from the loss until the estimator says it does without GPS
    regained_s: float  # from the return until it uses GPS again, for good
    distance_m: float
    back_within_m: float
    back_s: float  # from the return until it stays that close to the circle
    bank_margin_deg: float  # over the configured roll limit
    floor_m: float
    after_s: float  # graded this long past the return


@dataclass(frozen=True, slots=True)
class GpsLossCase:
    loiter_radius_m: float
    before_s: float
    duration_s: float
    limits: GpsLossLimits
    wind_at_loss: Wind | None = None  # the wind changes to this when the GPS is lost


@dataclass(frozen=True, slots=True)
class MissionLimits:
    """TC-001. Times are from the start of the mission."""

    read_back_m: float
    reach_m: float  # in plan, from each waypoint
    height_error_m: float
    complete_s: float
    bank_margin_deg: float  # over the configured roll limit
    floor_m: float


@dataclass(frozen=True, slots=True)
class MissionCase:
    waypoints: tuple[Waypoint, ...]
    limits: MissionLimits


# What makes a run a test at all.
MAX_GAP_S = 0.5  # in truth, and MAX_GPS_GAP_S in the raw GPS
MAX_GPS_GAP_S = 1.0
FAULT_TIMING_S = 0.2  # SYS-FLT-001
GPS_LAG_S = 0.5  # the receiver takes this long to follow a change
EDGE_S = 0.1  # a fix stamped this close to a change can show either position
GPS_TOLERANCE_M = 10.0  # raw GPS against truth, with or without the jump
STEADY_M = 5.0  # truth this close to one circle is a steady loiter
START_TOLERANCE_DEG = 15.0  # around the wanted starting point
MIN_ARC = 0.9  # of a lap, seen before the fault
GPS_SWITCH_S = 1.0  # the receiver takes this long to lose or regain its fix
CRUISE_S = 10.0  # in cruise before the RC loss
MIN_AWAY = 2.0  # arrival radii from home at the RC loss, or there is no way home to fly


def grade_error(error: RigError) -> Grade:
    """The grade of a run that stopped with an error."""
    verdict = Verdict.INVALID if isinstance(error, LinkSilentError) else Verdict.ERROR
    return Grade(verdict, str(error))


def bearing_off_deg(bearing_deg: float, wanted_deg: float) -> float:
    """From -180 to 180."""
    return (bearing_deg - wanted_deg + 180) % 360 - 180


def grade_jump(
    recording: Recording, case: JumpCase, start_bearing_deg: float | None = None
) -> Grade:
    """TC-202: a GPS position jump in a loiter, from anywhere or from one point of the circle."""
    if (broken := _unusable(recording)) is not None:
        return broken
    limits = case.limits
    try:
        start, end = _fault_times(recording, GPS_JUMP, case.duration_s)
        loiter = _steady_loiter(recording, start, case.before_s, start_bearing_deg)
        plane, circle = loiter.plane, loiter.circle
        _need_jump(recording, plane, case, start, end)
    except _InvalidError as error:
        return Grade(Verdict.INVALID, str(error))

    stop = end + limits.after_s
    truth = _between(recording.truth, start, stop)
    checks = [
        Check.at_most(
            "furthest from the circle, m",
            max((circle.distance(_point(plane, t)) for t in truth), default=math.inf),
            limits.distance_m,
        ),
        *_envelope(recording, start, stop, limits.bank_margin_deg, limits.floor_m),
    ]
    facts = loiter.facts | {
        "largest estimate error, m": _largest_error(recording, plane, start, stop),
    }
    return _judge(recording, checks, facts, start, stop)


def grade_gps_loss(
    recording: Recording, case: GpsLossCase, start_bearing_deg: float | None = None
) -> Grade:
    """TC-201: no GPS fix for a while in a loiter."""
    if (broken := _unusable(recording)) is not None:
        return broken
    limits = case.limits
    try:
        start, end = _fault_times(recording, GPS_LOSS, case.duration_s)
        loiter = _steady_loiter(recording, start, case.before_s, start_bearing_deg)
        if _between(recording.raw_gps, start + GPS_SWITCH_S, end):
            raise _InvalidError("the receiver still had a fix during the loss")
        recorded_until = recording.truth[-1].t_s
        if recorded_until > end + GPS_SWITCH_S and not _between(
            recording.raw_gps, end, end + GPS_SWITCH_S
        ):
            raise _InvalidError("the receiver did not regain its fix")
        if [f.on for f in recording.gps_in_use if f.t_s <= start][-1:] != [True]:
            raise _InvalidError("the estimator did not use GPS before the loss")
    except _InvalidError as error:
        return Grade(Verdict.INVALID, str(error))

    stop = end + limits.after_s
    changes = [f for f in recording.gps_in_use if start < f.t_s <= stop]
    noticed = min((f.t_s - start for f in changes if not f.on), default=math.inf)
    regained = changes[-1].t_s - end if changes and changes[-1].on else math.inf
    track = [
        (t.t_s - end, loiter.circle.distance(_point(loiter.plane, t)))
        for t in _between(recording.truth, start, stop)
    ]
    back = max((t for t, off in track if t >= 0 and off > limits.back_within_m), default=0.0)
    checks = [
        Check.at_most("GPS loss noticed after, s", noticed, limits.noticed_s),
        Check.at_most("GPS used again after, s", regained, limits.regained_s),
        Check.at_most(
            "furthest from the circle, m",
            max((off for _, off in track), default=math.inf),
            limits.distance_m,
        ),
        Check.at_most("back on the circle after, s", back, limits.back_s),
        *_envelope(recording, start, stop, limits.bank_margin_deg, limits.floor_m),
    ]
    facts = loiter.facts | {
        "largest estimate error, m": _largest_error(recording, loiter.plane, start, stop),
    }
    return _judge(recording, checks, facts, start, stop, gps_from=end + GPS_SWITCH_S)


def grade_rc_loss(recording: Recording, case: RcLossCase) -> Grade:
    """TC-101: the RC link is lost in cruise and does not come back."""
    if (broken := _unusable(recording)) is not None:
        return broken
    limits = case.limits
    plane = Plane(recording.truth[0].lat_deg, recording.truth[0].lon_deg)  # home
    try:
        if [f.name for f in recording.faults] != [RC_LOSS]:
            raise _InvalidError(f"{len(recording.faults)} faults were injected, not one RC loss")
        fault = recording.faults[0]
        if fault.end_s is not None:
            raise _InvalidError("the RC link came back")
        start = fault.start_s
        _need_mode(recording, Mode.CRUISE, start - CRUISE_S, start)
        if any(t < start for t in recording.rc_failsafes_s):
            raise _InvalidError("an RC failsafe was reported before the loss")
        stop = start + limits.watch_s
        track = [
            (t.t_s - start, math.hypot(*_point(plane, t)))
            for t in _between(recording.truth, start, stop)
        ]
        if not track or track[0][1] < MIN_AWAY * limits.arrive_radius_m:
            raise _InvalidError("too close to home at the loss")
    except _InvalidError as error:
        return Grade(Verdict.INVALID, str(error))

    reported = min((t - start for t in recording.rc_failsafes_s), default=math.inf)
    returned = min(
        (m.t_s - start for m in recording.modes if m.text == Mode.RETURN and m.t_s >= start),
        default=math.inf,
    )
    arrived = min((t for t, away in track if away <= limits.arrive_radius_m), default=math.inf)
    checks = [
        Check.at_most(
            "failsafe reported after, s", reported, recording.rc_timeout_s + limits.report_margin_s
        ),
        Check.at_most(
            "return home begun after, s",
            returned,
            recording.return_timeout_s + limits.return_margin_s,
        ),
        Check.at_most("home after, s", arrived, limits.arrive_s),
        Check.at_most(
            f"furthest from home after {limits.arrive_s:.0f} s, m",
            max((away for t, away in track if t >= limits.arrive_s), default=math.inf),
            limits.arrive_radius_m,
        ),
        *_envelope(recording, start, stop, limits.bank_margin_deg, limits.floor_m),
    ]
    facts = {
        "distance from home at the loss, m": track[0][1],
        "furthest from home, m": max(away for _, away in track),
    }
    return _judge(recording, checks, facts, start, stop)


def grade_mission(recording: Recording, case: MissionCase) -> Grade:
    """TC-001: a mission, read back and then flown."""
    if (broken := _unusable(recording)) is not None:
        return broken
    limits = case.limits
    starts = [m.t_s for m in recording.modes if m.text == Mode.MISSION]
    if recording.faults or not starts:
        why = "a fault was injected" if recording.faults else "the mission was never started"
        return Grade(Verdict.INVALID, why)
    start, stop = starts[0], starts[0] + limits.complete_s
    plane = Plane(recording.truth[0].lat_deg, recording.truth[0].lon_deg)  # home
    track = [(t, _point(plane, t)) for t in _between(recording.truth, start, stop)]
    passes = _passes(track, case.waypoints, limits.reach_m)
    checks = [
        Check.at_most(
            "mission read back, largest difference, m",
            _mission_difference(case.waypoints, recording.mission),
            limits.read_back_m,
        ),
        Check.at_least("waypoints reached in order", len(passes), len(case.waypoints)),
        Check.at_most(
            "largest height error at a waypoint, m",
            max((abs(p.height_error_m) for p in passes), default=math.inf),
            limits.height_error_m,
        ),
        *_envelope(recording, start, stop, limits.bank_margin_deg, limits.floor_m),
    ]
    facts = {}
    for i, p in enumerate(passes, start=1):
        facts[f"waypoint {i} closest, m"] = p.distance_m
        facts[f"waypoint {i} after, s"] = p.t_s - start
    return _judge(recording, checks, facts, start, stop)


class _Pass(NamedTuple):
    t_s: float
    distance_m: float
    height_error_m: float


def _passes(
    track: Sequence[tuple[Truth, Point]], waypoints: Sequence[Waypoint], reach_m: float
) -> list[_Pass]:
    """The closest point of the first pass by each waypoint, in order, up to one that is missed."""
    passes: list[_Pass] = []
    i = 0
    for w in waypoints:
        best: _Pass | None = None
        while i < len(track):
            truth, point = track[i]
            distance = math.dist(point, (w.north_m, w.east_m))
            if distance <= reach_m and (best is None or distance < best.distance_m):
                best = _Pass(truth.t_s, distance, truth.height_m - w.height_m)
            elif best is not None and distance > reach_m:
                break
            i += 1
        if best is None:
            break
        passes.append(best)
    return passes


def _mission_difference(sent: Sequence[Waypoint], read_back: Sequence[Waypoint]) -> float:
    if len(sent) != len(read_back):
        return math.inf
    pairs = zip(sent, read_back, strict=True)
    return max(math.dist(astuple(a), astuple(b)) for a, b in pairs)


def grade_cruise(recording: Recording, limits: CruiseLimits) -> Grade:
    """TC-000: the rig check. Grades the last ``duration_s`` of the recording."""
    if (broken := _unusable(recording)) is not None:
        return broken
    stop = recording.truth[-1].t_s
    start = stop - limits.duration_s
    try:
        if recording.faults:
            raise _InvalidError("a fault was injected")
        _need_mode(recording, Mode.CRUISE, start, stop)
    except _InvalidError as error:
        return Grade(Verdict.INVALID, str(error))
    plane = Plane(recording.truth[0].lat_deg, recording.truth[0].lon_deg)
    truth = _between(recording.truth, start, stop)
    checks = [
        Check.at_most("longest link gap, s", recording.link_gap_s, limits.link_gap_s),
        Check.at_most("peak bank, deg", max(abs(t.roll_deg) for t in truth), limits.bank_deg),
        Check.at_most(
            "largest estimate error, m",
            _largest_error(recording, plane, start, stop),
            limits.estimate_error_m,
        ),
    ]
    return _judge(recording, checks, {}, start, stop)


def _envelope(
    recording: Recording, start: float, stop: float, bank_margin_deg: float, floor_m: float
) -> list[Check]:
    """The limits every fault test shares."""
    truth = _between(recording.truth, start, stop)
    airspeed = [a.ms for a in recording.true_airspeed if start <= a.t_s <= stop]
    return [
        Check.at_most(
            "peak bank, deg",
            max((abs(t.roll_deg) for t in truth), default=math.inf),
            recording.roll_limit_deg + bank_margin_deg,
        ),
        Check.at_least(
            "lowest height, m", min((t.height_m for t in truth), default=-math.inf), floor_m
        ),
        Check.at_least(
            "lowest airspeed, m/s",
            min(airspeed, default=-math.inf),
            recording.min_airspeed_ms,
        ),
    ]


def _judge(
    recording: Recording,
    checks: Sequence[Check],
    facts: dict[str, float],
    start: float,
    stop: float,
    gps_from: float | None = None,
) -> Grade:
    failed = [c.name for c in checks if not c.passed]
    if failed:
        return Grade(Verdict.FAIL, "broke: " + "; ".join(failed), tuple(checks), facts)
    try:
        _need_no_gaps("truth", recording.truth, start, stop, MAX_GAP_S)
        _need_no_gaps("airspeed", recording.true_airspeed, start, stop, MAX_GAP_S)
        _need_no_gaps("raw GPS", recording.raw_gps, gps_from or start, stop, MAX_GPS_GAP_S)
    except _InvalidError as error:
        return Grade(Verdict.INVALID, str(error), tuple(checks), facts)
    return Grade(Verdict.PASS, "", tuple(checks), facts)


def _unusable(recording: Recording) -> Grade | None:
    """A NaN compares false with everything, so it could slip past a limit."""
    if not (recording.truth and recording.true_airspeed and recording.raw_gps):
        return Grade(Verdict.ERROR, "the recording is empty")
    numbers: Iterable[tuple[float, ...]] = (
        *map(astuple, recording.truth),
        *map(astuple, recording.true_airspeed),
        *map(astuple, recording.raw_gps),
        *map(astuple, recording.estimate),
        (
            recording.roll_limit_deg,
            recording.min_airspeed_ms,
            recording.rc_timeout_s,
            recording.return_timeout_s,
            recording.link_gap_s,
        ),
    )
    if not all(math.isfinite(x) for row in numbers for x in row):
        return Grade(Verdict.ERROR, "the recording holds a number that is not finite")
    return None


def _between[T: (Truth, Position)](samples: Sequence[T], start: float, stop: float) -> Sequence[T]:
    low = bisect.bisect_left(samples, start, key=lambda s: s.t_s)
    return samples[low : bisect.bisect_right(samples, stop, key=lambda s: s.t_s)]


def _point(plane: Plane, sample: Truth | Position) -> Point:
    return plane.point(sample.lat_deg, sample.lon_deg)


def _fault_times(recording: Recording, name: str, duration_s: float) -> tuple[float, float]:
    if len(recording.faults) != 1:
        raise _InvalidError(f"{len(recording.faults)} faults were injected, not one")
    fault = recording.faults[0]
    if fault.name != name:
        raise _InvalidError(f"the fault was {fault.name}, not {name}")
    if fault.end_s is None:
        raise _InvalidError("the fault never ended")
    lasted = fault.end_s - fault.start_s
    if abs(lasted - duration_s) > FAULT_TIMING_S:
        raise _InvalidError(f"the fault lasted {lasted:.2f} s, not {duration_s:.0f} s")
    return fault.start_s, fault.end_s


class _Loiter(NamedTuple):
    plane: Plane
    circle: Circle
    facts: dict[str, float]


def _steady_loiter(
    recording: Recording, start: float, before_s: float, start_bearing_deg: float | None
) -> _Loiter:
    """The circle flown before a fault, which must be a real one, started where asked."""
    plane = Plane(recording.truth[0].lat_deg, recording.truth[0].lon_deg)
    _need_mode(recording, Mode.LOITER, start - before_s, start)
    _need_no_gaps("truth", recording.truth, start - before_s, start, MAX_GAP_S)
    truth = _between(recording.truth, start - before_s, start)
    points = [_point(plane, t) for t in truth]
    circle = fit_circle(points)
    if circle is None or max(map(circle.distance, points)) > STEADY_M:
        raise _InvalidError("not in a steady loiter before the fault")
    lap = sum(math.dist(a, b) for a, b in pairwise(points)) / (math.tau * circle.radius_m)
    if lap < MIN_ARC:
        raise _InvalidError(f"only {lap:.1f} of a lap before the fault")
    bearing = circle.bearing_deg(points[-1])
    if start_bearing_deg is not None and (
        abs(bearing_off_deg(bearing, start_bearing_deg)) > START_TOLERANCE_DEG
    ):
        raise _InvalidError(f"started at {bearing:.0f} deg, not {start_bearing_deg:.0f} deg")
    facts = {
        "circle radius, m": circle.radius_m,
        "bearing from the centre at the fault, deg": bearing,
        "peak bank before the fault, deg": max(abs(t.roll_deg) for t in truth),
    }
    return _Loiter(plane, circle, facts)


def _need_mode(recording: Recording, mode: Mode, start: float, stop: float) -> None:
    before = [m.text for m in recording.modes if m.t_s <= start]
    inside = [m.text for m in recording.modes if start < m.t_s <= stop]
    if [*before[-1:], *inside] != [mode] * (1 + len(inside)):
        raise _InvalidError(f"not in {mode} from {start:.1f} to {stop:.1f} s")


def _need_no_gaps(
    name: str, samples: Sequence[object], start: float, stop: float, longest_s: float
) -> None:
    times = [t for s in samples if start <= (t := s.t_s) <= stop]  # type: ignore[attr-defined]
    gap = max(b - a for a, b in pairwise([start, *times, stop]))
    if gap > longest_s:
        raise _InvalidError(f"{gap:.1f} s without {name}")


def _need_jump(
    recording: Recording, plane: Plane, case: JumpCase, start: float, end: float
) -> None:
    """The raw GPS must show this jump for this long, and nothing before or after (D-007)."""
    phases = (
        ("before", start - case.before_s, start - EDGE_S, GpsJump()),
        ("during", start + GPS_LAG_S, end - EDGE_S, case.jump),
        ("after", end + GPS_LAG_S, end + case.limits.after_s, GpsJump()),
    )
    for name, low, high, expected in phases:
        fixes = _between(recording.raw_gps, low, high)
        if not fixes and name != "after":  # an early stop is judged later
            raise _InvalidError(f"no raw GPS {name} the jump")
        for fix in fixes:
            true, seen = _truth_at(recording, plane, fix.t_s), _point(plane, fix)
            wanted = Point(true.north_m + expected.north_m, true.east_m + expected.east_m)
            if math.dist(wanted, seen) > GPS_TOLERANCE_M:
                raise _InvalidError(
                    f"raw GPS {name} the jump is not as expected at {fix.t_s:.1f} s"
                )


def _truth_at(recording: Recording, plane: Plane, t_s: float) -> Point:
    truth = recording.truth
    i = bisect.bisect_left(truth, t_s, key=lambda t: t.t_s)
    nearest = min(truth[max(i - 1, 0) : i + 1], key=lambda t: abs(t.t_s - t_s))
    return _point(plane, nearest)


def _largest_error(recording: Recording, plane: Plane, start: float, stop: float) -> float:
    errors = (
        math.dist(_point(plane, e), _truth_at(recording, plane, e.t_s))
        for e in _between(recording.estimate, start, stop)
    )
    return max(errors, default=math.inf)
