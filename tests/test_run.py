"""Scenario files and the runner, with a made-up autopilot (SYS-SCN-002, SYS-LOG-001)."""

import json
import math
from collections.abc import Sequence
from dataclasses import replace
from pathlib import Path
from types import TracebackType
from typing import Self

import pytest

from core.autopilot import Fault, LinkSilentError, Mode, Recording, State, Watch, Waypoint, Wind
from core.grade import Check, Grade, Verdict
from core.scenario import ScenarioError, load_scenario
from runner.run import exit_code, plan, run_job, run_jobs
from runner.summary import Flight, report
from tests.test_grade import LAT, LON, RADIUS, SCENARIOS, SPEED, at, cruise, loiter

GOOD = (SCENARIOS / "tc-202a.toml").read_text()


class FakePilot:
    """Flies a circle. Its folder's name decides what goes wrong."""

    def __init__(
        self, run_dir: Path, instance: int, speedup: int, watch: Watch | None = None
    ) -> None:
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

    def set_wind(self, wind: Wind) -> None: ...

    def set_loiter_radius(self, radius_m: float) -> None: ...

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
    assert (folder / "summary.md").read_text().count("| TC-202a-") == 8  # as tests, and as flights


def test_exit_codes() -> None:
    good, bad, void = (Grade(v) for v in (Verdict.PASS, Verdict.FAIL, Verdict.INVALID))
    assert exit_code([good]) == 0
    assert exit_code([good, bad]) == 1
    assert exit_code([good, bad, void]) == 2


def test_all_scenarios() -> None:
    names = [j.name for j in plan(sorted(SCENARIOS.glob("*.toml")))]
    assert len(names) == 26
    assert names[0] == "TC-000"


def test_smoke_flies_each_scenario_once() -> None:
    names = [j.name for j in plan(sorted(SCENARIOS.glob("*.toml")), smoke=True)]
    assert names == [
        "TC-000",
        "TC-001a",
        "TC-001b",
        "TC-101a",
        "TC-101b",
        "TC-101c",
        "TC-101d",
        "TC-201a-000",
        "TC-201b-000",
        "TC-201c-000",
        "TC-202a-000",
        "TC-202b-000",
        "TC-202c-000",
        "TC-202d-000",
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


def test_repeats_go_round_by_round() -> None:
    paths = [SCENARIOS / "tc-101a.toml", SCENARIOS / "tc-101b.toml"]
    names = [j.name for j in plan(paths, repeat=2)]
    assert names == ["TC-101a-r1", "TC-101b-r1", "TC-101a-r2", "TC-101b-r2"]


def test_report_shows_the_spread_of_repeats() -> None:
    def graded(verdict: Verdict, bank: float, height: float) -> Grade:
        checks = (Check.at_most("bank", bank, 55), Check.at_least("height", height, 30))
        return Grade(verdict, "", checks)

    grades = [
        graded(Verdict.PASS, 40, 90),
        graded(Verdict.FAIL, 56, 80),
        graded(Verdict.INVALID, 99, 1),  # not the test, so not in the spread
        Grade(Verdict.ERROR, "rig"),
    ]
    text = report(
        [Flight("T", f"T-r{i}", ("SYS-X",), g) for i, g in enumerate(grades)], "abc", "Px4"
    )
    assert "| T | 1 PASS, 1 FAIL, 1 INVALID, 1 ERROR | bank | 40.00 | 56.00 | at most 55 |" in text
    assert "| height | 80.00 | 90.00 | at least 30 |" in text
    assert "| T-r3 | SYS-X | ERROR | rig |" in text


class CruisingPilot(FakePilot):
    """Flies TC-000 and leaves a log behind."""

    def __init__(
        self, run_dir: Path, instance: int, speedup: int, watch: Watch | None = None
    ) -> None:
        super().__init__(run_dir, instance, speedup)
        run_dir.mkdir()
        (run_dir / "log.BIN").write_text("big")

    def finish(self) -> Recording:
        return replace(cruise(), link_gap_s=9.0 if self.job == "bad" else 0.0)


@pytest.mark.parametrize(
    ("name", "keep", "kept"), [("good", False, False), ("good", True, True), ("bad", False, True)]
)
def test_only_a_pass_loses_its_logs(tmp_path: Path, name: str, keep: bool, kept: bool) -> None:
    (job,) = plan([SCENARIOS / "tc-000.toml"])
    result = run_job(job, tmp_path / name, 0, 1, "abc", CruisingPilot, keep)
    assert result.verdict is (Verdict.FAIL if name == "bad" else Verdict.PASS)
    assert (tmp_path / name / "sim" / "log.BIN").exists() is kept
    assert (tmp_path / name / "result.json").exists()
