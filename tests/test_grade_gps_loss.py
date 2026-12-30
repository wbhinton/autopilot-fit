"""Testing the GPS loss grader with known-bad runs, one defect at a time (TC-201)."""

import math
from dataclasses import replace

import pytest

from core.autopilot import Airspeed, Event, FaultInterval, Flag, Mode, Recording, Truth
from core.geometry import METRES_PER_DEG
from core.grade import GpsLossCase, Verdict, grade_gps_loss
from core.scenario import load_scenario
from tests.test_grade import EAST_SCALE, LAT, LON, RADIUS, SCENARIOS, SPEED, at, broken, cut
from tests.test_grade import GOOD as LOITER

START, END, STOP = 40.0, 70.0, 131.0


def _case() -> GpsLossCase:
    test = load_scenario(SCENARIOS / "tc-201a.toml").test
    assert isinstance(test, GpsLossCase)
    return test


CASE = _case()


def _good() -> Recording:
    angles = [(i / 25, i / 25 * SPEED / RADIUS) for i in range(int(STOP * 25) + 1)]
    path = [at(t, RADIUS * math.cos(a), RADIUS * math.sin(a)) for t, a in angles]
    return replace(
        LOITER,
        truth=tuple(Truth(p.t_s, p.lat_deg, p.lon_deg, 100, 38, 2, 0) for p in path),
        true_airspeed=tuple(Airspeed(p.t_s, SPEED) for p in path),
        raw_gps=tuple(p for p in path[::5] if not START + 0.4 < p.t_s < END + 0.4),
        gps_in_use=(Flag(0, True), Flag(START + 4.2, False), Flag(END + 0.4, True)),
        estimate=tuple(path),
        faults=(FaultInterval("gps-loss", START, END),),
    )


GOOD = _good()


def adrift(start: float, stop: float, off_m: float) -> Recording:
    """That far outside the circle for a while. The GPS plays no part in it."""
    scale = (RADIUS + off_m) / RADIUS

    def move(t: Truth) -> Truth:
        if not start <= t.t_s <= stop:
            return t
        north, east = (t.lat_deg - LAT) * METRES_PER_DEG, (t.lon_deg - LON) * EAST_SCALE
        there = at(t.t_s, north * scale, east * scale)
        return replace(t, lat_deg=there.lat_deg, lon_deg=there.lon_deg)

    return replace(GOOD, truth=tuple(map(move, GOOD.truth)))


def test_good_run_passes() -> None:
    grade = grade_gps_loss(GOOD, CASE)
    assert grade.verdict is Verdict.PASS, grade.reason
    assert len(grade.checks) == 7


def test_drifting_a_little_and_coming_back_passes() -> None:
    grade = grade_gps_loss(adrift(50, END + 20, 29), CASE)
    assert grade.verdict is Verdict.PASS
    assert [c.value for c in grade.checks if "back on" in c.name] == [pytest.approx(20, abs=0.1)]


BAD = {
    "never noticed": (
        replace(GOOD, gps_in_use=GOOD.gps_in_use[:1]),
        ["GPS loss noticed after", "GPS used again after"],
    ),
    "noticed late": (
        replace(GOOD, gps_in_use=(Flag(0, True), Flag(START + 6, False), Flag(END, True))),
        ["GPS loss noticed after"],
    ),
    "never regained": (
        replace(GOOD, gps_in_use=GOOD.gps_in_use[:2]),
        ["GPS used again after"],
    ),
    "regained for a moment": (
        replace(GOOD, gps_in_use=(*GOOD.gps_in_use, Flag(END + 5, False))),
        ["GPS used again after"],
    ),
    "too far away": (adrift(50, 60, 31), ["furthest from the circle"]),
    "back late": (adrift(50, END + 31, 11), ["back on the circle after"]),
    "bank": (
        replace(GOOD, truth=tuple(replace(t, roll_deg=56) for t in GOOD.truth)),
        ["peak bank"],
    ),
}


@pytest.mark.parametrize("name", BAD)
def test_broken_limit_fails(name: str) -> None:
    recording, expected = BAD[name]
    grade = grade_gps_loss(recording, CASE)
    assert grade.verdict is Verdict.FAIL, grade
    assert broken(grade) == expected


NOT_A_TEST = {
    "another fault": (
        replace(GOOD, faults=(FaultInterval("gps-jump", START, END),)),
        "not gps-loss",
    ),
    "too short": (replace(GOOD, faults=(FaultInterval("gps-loss", START, 60),)), "lasted"),
    "fix never lost": (
        replace(GOOD, raw_gps=tuple(at(t / 5, 0, 0) for t in range(int(STOP * 5)))),
        "still had a fix",
    ),
    "fix never back": (
        replace(GOOD, raw_gps=tuple(p for p in GOOD.raw_gps if p.t_s < START)),
        "did not regain",
    ),
    "fix lost again": (
        replace(GOOD, raw_gps=tuple(p for p in GOOD.raw_gps if p.t_s < END + 10)),
        "without raw GPS",
    ),
    "GPS not in use": (replace(GOOD, gps_in_use=(Flag(0, False),)), "did not use GPS"),
    "not in a loiter": (replace(GOOD, modes=(Event(0, Mode.CRUISE),)), "not in loiter"),
    "stopped early": (cut(GOOD, END + 20), "without truth"),
}


@pytest.mark.parametrize("name", NOT_A_TEST)
def test_a_run_that_was_not_the_test_is_invalid(name: str) -> None:
    recording, reason = NOT_A_TEST[name]
    grade = grade_gps_loss(recording, CASE)
    assert grade.verdict is Verdict.INVALID, grade
    assert reason in grade.reason
