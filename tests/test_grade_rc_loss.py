"""Testing the RC loss grader with known-bad runs, one defect at a time (TC-101)."""

import math
from collections.abc import Callable
from dataclasses import replace
from itertools import pairwise

import pytest

from core.autopilot import Airspeed, Event, FaultInterval, Mode, Recording, Truth
from core.grade import RcLossCase, Verdict, grade_rc_loss
from core.scenario import load_scenario
from tests.test_grade import GOOD as LOITER
from tests.test_grade import SCENARIOS, at, broken, cut

LOSS = 40.0


def _case() -> RcLossCase:
    test = load_scenario(SCENARIOS / "tc-101a.toml").test
    assert isinstance(test, RcLossCase)
    return test


CASE = _case()
Legs = list[tuple[float, float]]  # time, distance north of home
HOME: Legs = [(0, 0), (LOSS, 800), (LOSS + 5, 850), (LOSS + 40, 97), (LOSS + 91, 97)]


def run(legs: Legs = HOME) -> Recording:
    """Straight out, and straight back at the failsafe."""
    truth = []
    for i in range(int(legs[-1][0] * 25) + 1):
        t = i / 25
        a, b = next((a, b) for a, b in pairwise(legs) if a[0] <= t <= b[0])
        p = at(t, a[1] + (b[1] - a[1]) * (t - a[0]) / (b[0] - a[0]), 0)
        truth.append(Truth(t, p.lat_deg, p.lon_deg, 100, 5, 2, 0))
    path = [replace(LOITER.raw_gps[0], t_s=t.t_s) for t in truth]
    return replace(
        LOITER,
        truth=tuple(truth),
        true_airspeed=tuple(Airspeed(t.t_s, 22) for t in truth),
        raw_gps=tuple(path),
        estimate=tuple(path),
        modes=(Event(0, Mode.CRUISE), Event(LOSS + 1.2, "CIRCLE"), Event(LOSS + 5.2, Mode.RETURN)),
        rc_failsafes_s=(LOSS + 1.2,),
        faults=(FaultInterval("rc-loss", LOSS, None),),
    )


GOOD = run()


def test_good_run_passes() -> None:
    grade = grade_rc_loss(GOOD, CASE)
    assert grade.verdict is Verdict.PASS, grade.reason
    assert len(grade.checks) == 7
    assert grade.facts["distance from home at the loss, m"] == pytest.approx(800, abs=1)


def every(edit: Callable[[Truth], Truth]) -> Recording:
    return replace(GOOD, truth=tuple(edit(t) if t.t_s == LOSS + 20 else t for t in GOOD.truth))


BAD = {
    "never reported": (replace(GOOD, rc_failsafes_s=()), ["failsafe reported after"]),
    "reported late": (
        replace(GOOD, rc_failsafes_s=(LOSS + 1.6,)),
        ["failsafe reported after"],
    ),
    "never returned": (replace(GOOD, modes=GOOD.modes[:2]), ["return home begun after"]),
    "flew on": (
        run([(0, 0), (LOSS, 800), (LOSS + 91, 2800)]),
        ["home after", "furthest from home after 60 s"],
    ),
    "slow way home": (
        run([(0, 0), (LOSS, 800), (LOSS + 70, 97), (131, 97)]),
        ["home after", "furthest from home after 60 s"],
    ),
    "left home again": (run([*HOME[:4], (131, 300)]), ["furthest from home after 60 s"]),
    "bank": (every(lambda t: replace(t, roll_deg=-56)), ["peak bank"]),
    "height": (every(lambda t: replace(t, height_m=29)), ["lowest height"]),
}


@pytest.mark.parametrize("name", BAD)
def test_broken_limit_fails(name: str) -> None:
    recording, expected = BAD[name]
    grade = grade_rc_loss(recording, CASE)
    assert grade.verdict is Verdict.FAIL
    assert broken(grade) == expected


NOT_A_TEST = {
    "no fault": (replace(GOOD, faults=()), "0 faults"),
    "another fault": (replace(GOOD, faults=LOITER.faults), "not one RC loss"),
    "link came back": (replace(GOOD, faults=(FaultInterval("rc-loss", LOSS, 60),)), "came back"),
    "not in cruise": (replace(GOOD, modes=(Event(0, Mode.LOITER),)), "not in cruise"),
    "failsafe before the loss": (
        replace(GOOD, rc_failsafes_s=(LOSS - 5, LOSS + 1.2)),
        "before the loss",
    ),
    "already home": (run([(0, 0), (LOSS, 200), (131, 97)]), "too close"),
    "stopped early": (cut(GOOD, LOSS + 60), "without truth"),
}


@pytest.mark.parametrize("name", NOT_A_TEST)
def test_a_run_that_was_not_the_test_is_invalid(name: str) -> None:
    recording, reason = NOT_A_TEST[name]
    grade = grade_rc_loss(recording, CASE)
    assert grade.verdict is Verdict.INVALID, grade
    assert reason in grade.reason


def test_a_timeout_that_is_not_finite_is_an_error() -> None:
    assert grade_rc_loss(replace(GOOD, rc_timeout_s=math.nan), CASE).verdict is Verdict.ERROR
