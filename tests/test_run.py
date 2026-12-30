"""Scenario files and the runner, with a made-up autopilot (SYS-SCN-002, SYS-LOG-001)."""

import json
import math
from collections.abc import Sequence
from pathlib import Path
from types import TracebackType
from typing import Self

import pytest

from core.autopilot import Fault, LinkSilentError, Mode, Recording, State, Waypoint
from core.grade import Grade, Verdict
from core.scenario import ScenarioError, load_scenario
from runner.run import exit_code, plan, run_jobs
from tests.test_grade import LAT, LON, RADIUS, SCENARIOS, SPEED, at, loiter

GOOD = (SCENARIOS / "tc-202a.toml").read_text()


class FakePilot:
    """Flies a circle. Its folder's name decides what goes wrong."""

    def __init__(self, run_dir: Path, instance: int, speedup: int) -> None:
        self.job = run_dir.parent.name
        self.t_s = 0.0
        self.calls: list[tuple[str, float]] = []

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        trace: TracebackType | None,
    ) -> None: ...

    def bearing(self) -> float:
        return math.degrees(self.t_s * SPEED / RADIUS) % 360

    def state(self) -> State:
        angle = math.radians(self.bearing())
        p = at(self.t_s, RADIUS * math.cos(angle), RADIUS * math.sin(angle))
        return State(self.t_s, Mode.LOITER, True, 100, p.lat_deg, p.lon_deg)

    def wait_until(self, t_s: float) -> None:
        self.t_s = max(self.t_s, t_s)

    def takeoff(self, height_m: float) -> None:
        if self.job.endswith("090"):
            raise LinkSilentError("silent")
        if self.job.endswith("180"):
            raise KeyError("a defect of ours")

    def upload_mission(self, waypoints: Sequence[Waypoint]) -> None: ...

    def set_mode(self, mode: Mode) -> None: ...

    def start_fault(self, fault: Fault) -> None:
        wanted = float(self.job[-3:])
        assert abs((self.bearing() - wanted + 180) % 360 - 180) < 3
        self.calls.append(("start", self.t_s))

    def stop_fault(self, fault: Fault) -> None:
        self.calls.append(("stop", self.t_s))

    def finish(self) -> Recording:
        (_, start), (_, stop) = self.calls
        assert stop - start == pytest.approx(5)
        assert self.t_s >= stop + 30
        return loiter()  # started at another point than 0 or 270 deg


def test_one_bad_flight_does_not_stop_the_others(tmp_path: Path) -> None:
    jobs = plan([SCENARIOS / "tc-202a.toml"])
    folder = tmp_path / "out"
    results = run_jobs(jobs, folder, 2, 1, FakePilot)
    assert [j.name[-3:] for j in jobs] == ["000", "090", "180", "270"]
    assert [r.verdict for r in results] == ["INVALID", "INVALID", "ERROR", "INVALID"]
    assert "started at" in results[0].reason and "started at" in results[3].reason
    assert "silent" in results[1].reason
    assert "KeyError" in results[2].reason
    assert "a defect of ours" in (folder / "TC-202a-180" / "traceback.txt").read_text()
    stored = json.loads((folder / "TC-202a-000" / "result.json").read_text())
    assert stored["autopilot"] == "made up"
    assert stored["commit"]
    assert stored["verdict"] == "INVALID"
    assert (folder / "TC-202a-000" / "scenario.toml").read_text() == GOOD
    assert (folder / "TC-202a-000" / "parameters.json").exists()
    assert (folder / "summary.md").read_text().count("| TC-202a-") == 4


def test_exit_codes() -> None:
    good, bad, void = (Grade(v) for v in (Verdict.PASS, Verdict.FAIL, Verdict.INVALID))
    assert exit_code([good]) == 0
    assert exit_code([good, bad]) == 1
    assert exit_code([good, bad, void]) == 2


def test_all_scenarios() -> None:
    names = [j.name for j in plan(sorted(SCENARIOS.glob("*.toml")))]
    assert len(names) == 13
    assert names[0] == "TC-000"


def test_smoke_flies_each_scenario_once() -> None:
    names = [j.name for j in plan(sorted(SCENARIOS.glob("*.toml")), smoke=True)]
    assert names == [
        "TC-000",
        "TC-001",
        "TC-101a",
        "TC-101b",
        "TC-201-000",
        "TC-202a-000",
        "TC-202b-000",
    ]


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ("distance_m", "distence_m", "distence_m"),
        ("floor_m = 30\n", "", "floor_m"),
        ("settle_s", "setle_s", "setle_s"),
        ("east_m", "west_m", "west_m"),
        ("duration_s = 5\n", "", "duration_s"),
        ("start_bearings_deg = [0, 90, 180, 270]", "", "start_bearings_deg"),
        ("[gps_jump]", "[gps_drift]", "gps_jump"),
        ("requirements = [", "requirements = []\nx = [", "no requirement"),
    ],
)
def test_a_wrong_scenario_file_is_refused(tmp_path: Path, old: str, new: str, message: str) -> None:
    assert GOOD.count(old) >= 1
    path = tmp_path / "bad.toml"
    path.write_text(GOOD.replace(old, new, 1))
    with pytest.raises(ScenarioError, match=message):
        load_scenario(path)


def test_made_up_circle_is_where_the_fake_flies() -> None:
    state = FakePilot(Path("x/y"), 0, 1).state()
    assert (state.lat_deg, state.lon_deg) == pytest.approx((LAT + RADIUS / 111319.49, LON))


@pytest.mark.parametrize(
    ("old", "new"), [("no-pulses", "no-puls"), ("signal", "sign"), ("arrive_s", "arive_s")]
)
def test_a_wrong_rc_loss_is_refused(tmp_path: Path, old: str, new: str) -> None:
    text = (SCENARIOS / "tc-101a.toml").read_text()
    path = tmp_path / "bad.toml"
    path.write_text(text.replace(old, new))
    with pytest.raises(ScenarioError):
        load_scenario(path)
