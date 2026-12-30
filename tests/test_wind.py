"""Was the wind as asked, measured from truth, with made-up flights (SYS-SCN-003)."""

import math
from dataclasses import replace
from pathlib import Path

import pytest

from core.autopilot import CALM, Airspeed, Recording, Truth, Wind
from core.fly import grade
from core.grade import Verdict
from core.scenario import Scenario, ScenarioError, load_scenario
from core.wind import blowing_to, mean_wind, wrong_wind
from tests.test_grade import RADIUS, SCENARIOS, SPEED, at
from tests.test_grade_gps_loss import CASE, END, GOOD, START, STOP

WEST = Wind(8, 270, 0)
CALM_AIR = load_scenario(SCENARIOS / "tc-201a.toml")
TURNING = load_scenario(SCENARIOS / "tc-201c.toml")


def straight(wind: Wind, heading_deg: float) -> Recording:
    drift, heading = blowing_to(wind), math.radians(heading_deg)
    truth = []
    for i in range(30 * 25 + 1):
        t = i / 25
        p = at(
            t,
            t * (SPEED * math.cos(heading) + drift.north_m),
            t * (SPEED * math.sin(heading) + drift.east_m),
        )
        truth.append(Truth(t, p.lat_deg, p.lon_deg, 100, 0, 0, heading_deg))
    speeds = tuple(Airspeed(t.t_s, SPEED) for t in truth)
    return replace(GOOD, truth=tuple(truth), true_airspeed=speeds)


def test_wind_from_the_west_blows_east() -> None:
    assert blowing_to(WEST) == pytest.approx((0, 8))


@pytest.mark.parametrize("heading", [0, 60, 90, 200, 315])
def test_wind_is_measured_on_any_heading(heading: float) -> None:
    flight = straight(WEST, heading)
    assert mean_wind(flight, 5, 25) == pytest.approx((0, 8), abs=0.05)
    assert wrong_wind(flight, WEST, 5, 25) == ""


@pytest.mark.parametrize("asked", [CALM, Wind(8, 90, 0), Wind(8, 300, 0), Wind(5, 270, 0)])
def test_another_wind_is_told_apart(asked: Wind) -> None:
    assert "the wind was 8.0 m/s from 270" in wrong_wind(straight(WEST, 60), asked, 5, 25)


def headed(recording: Recording) -> Recording:
    """The made-up loiter with the nose along its path, as in calm air."""
    truth = tuple(
        replace(t, yaw_deg=(math.degrees(t.t_s * SPEED / RADIUS) + 90) % 360)
        for t in recording.truth
    )
    return replace(recording, truth=truth)


def asking(wind: Wind) -> Scenario:
    return replace(CALM_AIR, wind=wind)


def test_only_the_wind_asked_for_counts() -> None:
    flight = headed(GOOD)
    assert grade(flight, CALM_AIR, None).verdict is Verdict.PASS
    result = grade(flight, asking(WEST), None)
    assert result.verdict is Verdict.INVALID
    assert "the wind was 0.0 m/s" in result.reason


def test_a_change_of_wind_that_never_came_is_invalid() -> None:
    test = replace(CASE, wind_at_loss=Wind(5, 0, 0))
    result = grade(headed(GOOD), replace(TURNING, wind=CALM, test=test), None)
    assert result.verdict is Verdict.INVALID
    assert "not 5.0 from 0" in result.reason


def test_a_crash_is_not_mistaken_for_wrong_wind() -> None:
    """On the ground, speed and heading say nothing about the wind (D-017)."""
    down = START + 16
    flight = headed(GOOD)
    crashed = replace(
        flight,
        truth=tuple(t if t.t_s < down else replace(t, height_m=0, yaw_deg=0) for t in flight.truth),
    )
    test = replace(CASE, wind_at_loss=Wind(5, 0, 0))
    result = grade(crashed, replace(TURNING, wind=CALM, test=test), None)
    assert result.verdict is Verdict.FAIL
    assert down < END < STOP


@pytest.mark.parametrize(("old", "new"), [("from_deg = 270\n", ""), ("speed_ms", "sped_ms")])
def test_a_wrong_wind_table_is_refused(tmp_path: Path, old: str, new: str) -> None:
    path = tmp_path / "bad.toml"
    path.write_text((SCENARIOS / "tc-201b.toml").read_text().replace(old, new, 1))
    with pytest.raises(ScenarioError, match="Wind"):
        load_scenario(path)
