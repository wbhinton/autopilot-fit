"""Testing the grader: a good run passes, and each known-bad run gets the right verdict.

SYS-GRD-001 and SYS-GRD-003. The runs are made up, one defect at a time.
"""

import math
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path

import pytest

from core.autopilot import (
    Airspeed,
    Event,
    FaultInterval,
    Flag,
    LinkSilentError,
    Mode,
    Position,
    Recording,
    RigError,
    Truth,
)
from core.geometry import METRES_PER_DEG
from core.grade import (
    CruiseLimits,
    Grade,
    JumpCase,
    Verdict,
    grade_cruise,
    grade_error,
    grade_jump,
)
from core.scenario import load_scenario

SCENARIOS = Path(__file__).resolve().parent.parent / "scenarios"


def cruise_limits(name: str) -> CruiseLimits:
    test = load_scenario(SCENARIOS / name).test
    assert isinstance(test, CruiseLimits)
    return test


def jump_case(name: str) -> JumpCase:
    test = load_scenario(SCENARIOS / name).test
    assert isinstance(test, JumpCase)
    return test


TC_202A, TC_202B = jump_case("tc-202a.toml"), jump_case("tc-202b.toml")
TC_000 = cruise_limits("tc-000.toml")
LAT, LON = -35.0, 149.0
EAST_SCALE = METRES_PER_DEG * math.cos(math.radians(LAT))
RADIUS, SPEED = 97.0, 22.0
START, END, STOP = 40.0, 45.0, 80.0
Edit = Callable[[Truth], Truth]


def at(t: float, north: float, east: float) -> Position:
    return Position(t, LAT + north / METRES_PER_DEG, LON + east / EAST_SCALE)


def moved(p: Position, east: float) -> Position:
    return replace(p, lon_deg=p.lon_deg + east / EAST_SCALE)


def loiter(jump_m: float = 50.0, end: float = END, radius: float = RADIUS) -> Recording:
    """A loiter that ignores the jump."""
    path = []
    for i in range(int(STOP * 25) + 1):
        angle = i / 25 * SPEED / radius
        path.append(at(i / 25, radius * math.cos(angle), radius * math.sin(angle)))
    return Recording(
        version="made up",
        parameters={},
        roll_limit_deg=45,
        min_airspeed_ms=10,
        rc_timeout_s=1,
        return_timeout_s=5,
        truth=tuple(Truth(p.t_s, p.lat_deg, p.lon_deg, 100, 38, 2, 0) for p in path),
        true_airspeed=tuple(Airspeed(p.t_s, SPEED) for p in path),
        raw_gps=tuple(moved(p, jump_m if START <= p.t_s < end else 0) for p in path[::5]),
        estimate=tuple(path),
        gps_in_use=(Flag(0, True),),
        modes=(Event(0, Mode.LOITER),),
        messages=(),
        rc_failsafes_s=(),
        faults=(FaultInterval("gps-jump", START, end),),
    )


def edited(edit: Edit, start: float = 46, stop: float = 48) -> Recording:
    good = loiter()
    truth = tuple(edit(t) if start <= t.t_s <= stop else t for t in good.truth)
    return replace(good, truth=truth)


def cut(recording: Recording, stop: float) -> Recording:
    return replace(
        recording,
        truth=tuple(t for t in recording.truth if t.t_s <= stop),
        true_airspeed=tuple(a for a in recording.true_airspeed if a.t_s <= stop),
        raw_gps=tuple(p for p in recording.raw_gps if p.t_s <= stop),
        estimate=tuple(p for p in recording.estimate if p.t_s <= stop),
    )


def broken(grade: Grade) -> list[str]:
    return [c.name.split(",")[0] for c in grade.checks if not c.passed]


def test_good_run_passes() -> None:
    grade = grade_jump(loiter(), TC_202A)
    assert grade.verdict is Verdict.PASS, grade.reason
    assert len(grade.checks) == 4
    assert grade.facts["circle radius, m"] == pytest.approx(RADIUS, abs=0.1)


@pytest.mark.parametrize(
    ("name", "edit"),
    [
        ("peak bank", lambda t: replace(t, roll_deg=55.1)),
        ("peak bank", lambda t: replace(t, roll_deg=-55.1)),
        ("lowest height", lambda t: replace(t, height_m=29.9)),
    ],
)
def test_broken_limit_fails(name: str, edit: Edit) -> None:
    grade = grade_jump(edited(edit), TC_202A)
    assert grade.verdict is Verdict.FAIL
    assert broken(grade) == [name]


def test_slow_flight_fails() -> None:
    good = loiter()
    slow = tuple(replace(a, ms=9.9) if a.t_s == 50 else a for a in good.true_airspeed)
    assert broken(grade_jump(replace(good, true_airspeed=slow), TC_202A)) == ["lowest airspeed"]


@pytest.mark.parametrize("offset_m", [-26, 26])
def test_leaving_the_circle_fails(offset_m: float) -> None:
    """Truth and GPS move together here: the aircraft really is somewhere else."""
    good = loiter()
    scale = (RADIUS + offset_m) / RADIUS

    def shift[T: (Truth, Position)](p: T) -> T:
        if not 50 <= p.t_s <= 55:
            return p
        lat, lon = LAT + (p.lat_deg - LAT) * scale, LON + (p.lon_deg - LON) * scale
        return replace(p, lat_deg=lat, lon_deg=lon)

    away = replace(
        good, truth=tuple(map(shift, good.truth)), raw_gps=tuple(map(shift, good.raw_gps))
    )
    assert broken(grade_jump(away, TC_202A)) == ["furthest from the circle"]


def test_a_wrong_estimate_alone_does_not_fail() -> None:
    """Truth is judged, not what the autopilot believes."""
    good = loiter()
    lost = replace(good, estimate=tuple(moved(p, 500) for p in good.estimate))
    grade = grade_jump(lost, TC_202A)
    assert grade.verdict is Verdict.PASS
    assert grade.facts["largest estimate error, m"] == pytest.approx(500, abs=1)


GOOD = loiter()
NOT_A_TEST = {
    "no fault": replace(GOOD, faults=()),
    "two faults": replace(GOOD, faults=GOOD.faults * 2),
    "never ended": replace(GOOD, faults=(FaultInterval("gps-jump", START, None),)),
    "too short": loiter(end=END - 0.3),
    "jump never arrived": loiter(jump_m=0),
    "wrong direction": loiter(jump_m=-50),
    "too small": loiter(jump_m=35),
    "still on afterwards": replace(loiter(end=50), faults=GOOD.faults),
    "wrong mode": replace(GOOD, modes=(Event(0, "RTL"),)),
    "just arrived in the loiter": replace(GOOD, modes=(Event(0, "RTL"), Event(20, Mode.LOITER))),
    "no lap flown": loiter(radius=1000),
    "stopped early": cut(GOOD, END + 20),
    "gap in truth": replace(GOOD, truth=tuple(t for t in GOOD.truth if not 50 < t.t_s < 51)),
    "gap in airspeed": replace(
        GOOD, true_airspeed=tuple(a for a in GOOD.true_airspeed if not 50 < a.t_s < 51)
    ),
    "no GPS after the jump": replace(GOOD, raw_gps=tuple(p for p in GOOD.raw_gps if p.t_s < END)),
    "straight line": replace(
        GOOD, truth=tuple(replace(t, lat_deg=LAT + t.t_s / 5000, lon_deg=LON) for t in GOOD.truth)
    ),
}


REASONS = {
    "no fault": "0 faults",
    "two faults": "2 faults",
    "never ended": "never ended",
    "too short": "lasted 4.70",
    "jump never arrived": "raw GPS during",
    "wrong direction": "raw GPS during",
    "too small": "raw GPS during",
    "still on afterwards": "raw GPS after",
    "wrong mode": "not in loiter",
    "just arrived in the loiter": "not in loiter",
    "no lap flown": "of a lap",
    "stopped early": "without truth",
    "gap in truth": "without truth",
    "gap in airspeed": "without airspeed",
    "no GPS after the jump": "without raw GPS",
    "straight line": "steady loiter",
}


@pytest.mark.parametrize("name", NOT_A_TEST)
def test_a_run_that_was_not_the_test_is_invalid(name: str) -> None:
    """Each for its own reason, not for another defect."""
    grade = grade_jump(NOT_A_TEST[name], TC_202A)
    assert grade.verdict is Verdict.INVALID, grade
    assert REASONS[name] in grade.reason


def test_the_wrong_case_is_invalid() -> None:
    assert grade_jump(loiter(), TC_202B).verdict is Verdict.INVALID


def test_a_crash_that_ends_the_recording_still_fails() -> None:
    crash = cut(edited(lambda t: replace(t, height_m=0.0), start=47), 48)
    assert grade_jump(crash, TC_202A).verdict is Verdict.FAIL


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_a_number_that_is_not_finite_is_an_error(bad: float) -> None:
    run = edited(lambda t: replace(t, roll_deg=bad))
    assert grade_jump(run, TC_202A).verdict is Verdict.ERROR


def test_an_empty_recording_is_an_error() -> None:
    assert grade_jump(replace(GOOD, truth=()), TC_202A).verdict is Verdict.ERROR


def test_errors_of_the_rig() -> None:
    assert grade_error(LinkSilentError("silent")).verdict is Verdict.INVALID
    assert grade_error(RigError("no log")).verdict is Verdict.ERROR


def cruise() -> Recording:
    path = [at(i / 25, i / 25 * SPEED, 0) for i in range(70 * 25 + 1)]
    return replace(
        GOOD,
        truth=tuple(Truth(p.t_s, p.lat_deg, p.lon_deg, 100, 1, 2, 0) for p in path),
        true_airspeed=tuple(Airspeed(p.t_s, SPEED) for p in path),
        raw_gps=tuple(path[::5]),
        estimate=tuple(path),
        modes=(Event(0, Mode.TAKEOFF), Event(5, Mode.CRUISE)),
        faults=(),
    )


def test_rig_check() -> None:
    """TC-000."""
    good = cruise()
    assert grade_cruise(good, TC_000).verdict is Verdict.PASS
    assert broken(grade_cruise(replace(good, link_gap_s=0.6), TC_000)) == ["longest link gap"]
    lost = replace(good, estimate=tuple(moved(p, 11) for p in good.estimate))
    assert broken(grade_cruise(lost, TC_000)) == ["largest estimate error"]
    assert broken(grade_cruise(replace(good, estimate=()), TC_000)) == ["largest estimate error"]
    banked = replace(good, truth=tuple(replace(t, roll_deg=11) for t in good.truth))
    assert broken(grade_cruise(banked, TC_000)) == ["peak bank"]
    late = replace(good, modes=(Event(0, Mode.TAKEOFF), Event(20, Mode.CRUISE)))
    assert grade_cruise(late, TC_000).verdict is Verdict.INVALID
    assert grade_cruise(replace(good, faults=GOOD.faults), TC_000).verdict is Verdict.INVALID


def test_starting_point_is_checked_against_truth() -> None:
    bearing = math.degrees(START * SPEED / RADIUS) % 360
    assert grade_jump(GOOD, TC_202A, bearing + 10).verdict is Verdict.PASS
    grade = grade_jump(GOOD, TC_202A, bearing + 20)
    assert grade.verdict is Verdict.INVALID
    assert "started at" in grade.reason
