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

from core.autopilot import GpsJump, LinkSilentError, Mode, Position, Recording, RigError, Truth
from core.geometry import Plane, Point, fit_circle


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

    @classmethod
    def at_most(cls, name: str, value: float, limit: float) -> Check:
        return cls(name, value, limit, value <= limit)

    @classmethod
    def at_least(cls, name: str, value: float, limit: float) -> Check:
        return cls(name, value, limit, value >= limit)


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


# What makes a run a test at all.
MAX_GAP_S = 0.5  # in truth, and MAX_GPS_GAP_S in the raw GPS
MAX_GPS_GAP_S = 1.0
FAULT_TIMING_S = 0.2  # SYS-FLT-001
GPS_LAG_S = 0.5  # the receiver takes this long to follow a change
EDGE_S = 0.1  # a fix stamped this close to a change can show either position
GPS_TOLERANCE_M = 10.0  # raw GPS against truth, with or without the jump
BEFORE_S = 30.0  # of steady loiter before the jump: a little over one lap
STEADY_M = 5.0  # truth this close to one circle is a steady loiter
START_TOLERANCE_DEG = 15.0  # around the wanted starting point
MIN_ARC = 0.9  # of a lap, seen before the jump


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
        start, end = _fault_times(recording, case)
        plane = Plane(recording.truth[0].lat_deg, recording.truth[0].lon_deg)
        _need_mode(recording, Mode.LOITER, start - BEFORE_S, start)
        _need_no_gaps("truth", recording.truth, start - BEFORE_S, start, MAX_GAP_S)
        before = [_point(plane, t) for t in _between(recording.truth, start - BEFORE_S, start)]
        circle = fit_circle(before)
        if circle is None or max(map(circle.distance, before)) > STEADY_M:
            raise _InvalidError("not in a steady loiter before the jump")
        lap = sum(math.dist(a, b) for a, b in pairwise(before)) / (math.tau * circle.radius_m)
        if lap < MIN_ARC:
            raise _InvalidError(f"only {lap:.1f} of a lap before the jump")
        bearing = circle.bearing_deg(before[-1])
        if start_bearing_deg is not None and (
            abs(bearing_off_deg(bearing, start_bearing_deg)) > START_TOLERANCE_DEG
        ):
            raise _InvalidError(f"started at {bearing:.0f} deg, not {start_bearing_deg:.0f} deg")
        _need_jump(recording, plane, case.jump, start, end)
    except _InvalidError as error:
        return Grade(Verdict.INVALID, str(error))

    stop = end + limits.after_s
    truth = _between(recording.truth, start, stop)
    airspeed = [a.ms for a in recording.true_airspeed if start <= a.t_s <= stop]
    checks = [
        Check.at_most(
            "peak bank, deg",
            max(abs(t.roll_deg) for t in truth),
            recording.roll_limit_deg + limits.bank_margin_deg,
        ),
        Check.at_most(
            "furthest from the circle, m",
            max(circle.distance(_point(plane, t)) for t in truth),
            limits.distance_m,
        ),
        Check.at_least("lowest height, m", min(t.height_m for t in truth), limits.floor_m),
        Check.at_least(
            "lowest airspeed, m/s",
            min(airspeed, default=-math.inf),
            recording.min_airspeed_ms,
        ),
    ]
    facts = {
        "circle radius, m": circle.radius_m,
        "bearing from the centre at the jump, deg": bearing,
        "peak bank before the jump, deg": max(
            abs(t.roll_deg) for t in _between(recording.truth, start - BEFORE_S, start)
        ),
        "largest estimate error, m": _largest_error(recording, plane, start, stop),
    }
    return _judge(recording, checks, facts, start, stop)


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


def _judge(
    recording: Recording,
    checks: Sequence[Check],
    facts: dict[str, float],
    start: float,
    stop: float,
) -> Grade:
    failed = [c.name for c in checks if not c.passed]
    if failed:
        return Grade(Verdict.FAIL, "broke: " + "; ".join(failed), tuple(checks), facts)
    try:
        _need_no_gaps("truth", recording.truth, start, stop, MAX_GAP_S)
        _need_no_gaps("airspeed", recording.true_airspeed, start, stop, MAX_GAP_S)
        _need_no_gaps("raw GPS", recording.raw_gps, start, stop, MAX_GPS_GAP_S)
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
        (recording.roll_limit_deg, recording.min_airspeed_ms, recording.link_gap_s),
    )
    if not all(math.isfinite(x) for row in numbers for x in row):
        return Grade(Verdict.ERROR, "the recording holds a number that is not finite")
    return None


def _between[T: (Truth, Position)](samples: Sequence[T], start: float, stop: float) -> Sequence[T]:
    low = bisect.bisect_left(samples, start, key=lambda s: s.t_s)
    return samples[low : bisect.bisect_right(samples, stop, key=lambda s: s.t_s)]


def _point(plane: Plane, sample: Truth | Position) -> Point:
    return plane.point(sample.lat_deg, sample.lon_deg)


def _fault_times(recording: Recording, case: JumpCase) -> tuple[float, float]:
    if len(recording.faults) != 1:
        raise _InvalidError(f"{len(recording.faults)} faults were injected, not one")
    fault = recording.faults[0]
    if fault.end_s is None:
        raise _InvalidError("the jump never ended")
    lasted = fault.end_s - fault.start_s
    if abs(lasted - case.duration_s) > FAULT_TIMING_S:
        raise _InvalidError(f"the jump lasted {lasted:.2f} s, not {case.duration_s:.0f} s")
    return fault.start_s, fault.end_s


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


def _need_jump(recording: Recording, plane: Plane, jump: GpsJump, start: float, end: float) -> None:
    """The raw GPS must show this jump for this long, and nothing before or after (D-007)."""
    phases = (
        ("before", start - BEFORE_S, start - EDGE_S, GpsJump()),
        ("during", start + GPS_LAG_S, end - EDGE_S, jump),
        ("after", end + GPS_LAG_S, end + BEFORE_S, GpsJump()),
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
