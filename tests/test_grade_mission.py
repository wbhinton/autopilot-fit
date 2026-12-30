"""Testing the mission grader with known-bad runs, one defect at a time (TC-001)."""

import math
from dataclasses import replace

import pytest

from core.autopilot import Airspeed, Event, Mode, Recording, Truth, Waypoint
from core.grade import MissionCase, Verdict, grade_mission
from core.scenario import load_scenario
from tests.test_grade import GOOD as LOITER
from tests.test_grade import SCENARIOS, at, broken, cut


def _case() -> MissionCase:
    test = load_scenario(SCENARIOS / "tc-001a.toml").test
    assert isinstance(test, MissionCase)
    return test


CASE = _case()
ONE, TWO, THREE, FOUR = CASE.waypoints
BEGIN = 5.0


def run(*places: Waypoint, speed: float = 25.0) -> Recording:
    """From home straight from place to place, then on past the last one."""
    truth: list[Truth] = []
    here = Waypoint(0, 0, 100)
    beyond = Waypoint(places[-1].north_m, places[-1].east_m - 5000, 100)
    for there in (*places, beyond):
        leg = math.dist((here.north_m, here.east_m), (there.north_m, there.east_m))
        steps = max(1, round(leg / speed * 25))
        for i in range(steps):
            k, t = i / steps, len(truth) / 25
            north = here.north_m + k * (there.north_m - here.north_m)
            east = here.east_m + k * (there.east_m - here.east_m)
            p = at(t, north, east)
            height = here.height_m + k * (there.height_m - here.height_m) if t else 0.0
            truth.append(Truth(t, p.lat_deg, p.lon_deg, height, 5, 2, 0))
        here = there
    path = tuple(at(t.t_s, 0, 0) for t in truth[::5])
    return replace(
        LOITER,
        truth=tuple(truth),
        true_airspeed=tuple(Airspeed(t.t_s, speed) for t in truth),
        raw_gps=path,
        estimate=path,
        modes=(Event(0, Mode.TAKEOFF), Event(BEGIN, Mode.MISSION)),
        faults=(),
        mission=CASE.waypoints,
    )


GOOD = run(ONE, TWO, THREE, FOUR)


def shifted(w: Waypoint, north_m: float = 0, height_m: float = 0) -> Waypoint:
    return replace(w, north_m=w.north_m + north_m, height_m=w.height_m + height_m)


def test_good_run_passes() -> None:
    grade = grade_mission(GOOD, CASE)
    assert grade.verdict is Verdict.PASS, grade.reason
    assert len(grade.checks) == 6
    assert grade.facts["waypoint 4 closest, m"] < 2


READ_BACK, REACHED = "mission read back", "waypoints reached in order"
HEIGHT = "largest height error at a waypoint"
BAD = {
    "nothing read back": (replace(GOOD, mission=()), [READ_BACK]),
    "one missing": (replace(GOOD, mission=CASE.waypoints[:3]), [READ_BACK]),
    "one changed": (
        replace(GOOD, mission=(ONE, TWO, THREE, shifted(FOUR, height_m=0.2))),
        [READ_BACK],
    ),
    "two swapped": (replace(GOOD, mission=(TWO, ONE, THREE, FOUR)), [READ_BACK]),
    "wrong order": (run(ONE, THREE, TWO, FOUR), [REACHED]),
    "last one missed": (run(ONE, TWO, THREE, shifted(FOUR, north_m=-40)), [REACHED]),
    "none reached": (run(Waypoint(-3000, 0, 100)), [REACHED, HEIGHT]),
    "wrong height": (run(ONE, TWO, shifted(THREE, height_m=-16), FOUR), [HEIGHT]),
    "too slow": (run(ONE, TWO, THREE, FOUR, speed=14), [REACHED]),
    "bank": (
        replace(GOOD, truth=tuple(replace(t, roll_deg=56) for t in GOOD.truth)),
        ["peak bank"],
    ),
}


@pytest.mark.parametrize("name", BAD)
def test_broken_limit_fails(name: str) -> None:
    recording, expected = BAD[name]
    grade = grade_mission(recording, CASE)
    assert grade.verdict is Verdict.FAIL, grade
    assert broken(grade) == expected


NOT_A_TEST = {
    "fault": (replace(GOOD, faults=LOITER.faults), "fault"),
    "not started": (replace(GOOD, modes=GOOD.modes[:1]), "never started"),
    "stopped early": (cut(GOOD, 140), "without truth"),
}


@pytest.mark.parametrize("name", NOT_A_TEST)
def test_a_run_that_was_not_the_test_is_invalid(name: str) -> None:
    recording, reason = NOT_A_TEST[name]
    grade = grade_mission(recording, CASE)
    assert grade.verdict is Verdict.INVALID, grade
    assert reason in grade.reason
