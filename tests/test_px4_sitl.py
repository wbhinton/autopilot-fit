"""The PX4 adapter flying the real simulator. Checks the rig, not the autopilot."""

import math
import signal
from collections.abc import Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

import pytest

from adapters.px4.autopilot import Px4
from adapters.px4.sitl import Sitl
from core.autopilot import LinkSilentError, Live, Mode, Recording, RigError
from core.fly import fly, grade
from core.geometry import Plane
from core.grade import GpsLossCase, JumpCase, Verdict
from core.scenario import load_scenario
from runner.run import AUTOPILOTS

pytestmark = pytest.mark.sitl
SCENARIO = load_scenario(AUTOPILOTS["px4"][1] / "tc-202b.toml")
LOSS = load_scenario(AUTOPILOTS["px4"][1] / "tc-201b.toml")


class Flights:
    """TC-202b, watched, and TC-201b, at the same time."""

    def __init__(self, folder: Path, pool: ThreadPoolExecutor) -> None:
        self.seen: list[Live] = []
        self._jump = pool.submit(self._fly_jump, folder / "jump")
        self._windy = pool.submit(self._fly_windy, folder / "windy")

    def _fly_jump(self, run_dir: Path) -> Recording:
        with Px4(run_dir, 240, 6, self.seen.append) as plane:
            return fly(plane, SCENARIO, 0.0)

    def _fly_windy(self, run_dir: Path) -> Recording:
        with Px4(run_dir, 241, 6) as plane:
            return fly(plane, LOSS, 0.0)

    @staticmethod
    def get(flight: Future[Recording]) -> Recording:
        return flight.result()

    @property
    def jump(self) -> Recording:
        return self.get(self._jump)

    @property
    def windy(self) -> Recording:
        return self.get(self._windy)


@pytest.fixture(scope="module")
def flights(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Flights]:
    with ThreadPoolExecutor() as pool:
        yield Flights(tmp_path_factory.mktemp("px4"), pool)


def test_the_same_flight_passes_and_fails_by_its_limits(flights: Flights) -> None:
    """STK-006: the core grades PX4 as it is. The long jump must break the short one's limit."""
    result = grade(flights.jump, SCENARIO, 0.0)
    assert result.verdict is Verdict.PASS, result.reason
    assert isinstance(SCENARIO.test, JumpCase)
    tight = replace(SCENARIO.test, limits=replace(SCENARIO.test.limits, distance_m=25))
    result = grade(flights.jump, replace(SCENARIO, test=tight), 0.0)
    assert result.verdict is Verdict.FAIL
    assert result.reason == "broke: furthest from the circle, m"


def test_records_px4s_view(flights: Flights) -> None:
    """SYS-GRD-002 and SYS-CFG-001."""
    recording = flights.jump
    assert recording.version == "PX4 v1.18.0 (935addf1d6)"
    assert recording.parameters["FW_R_LIM"] == 45
    assert [m.text for m in recording.modes][-2:] == [Mode.TAKEOFF, Mode.LOITER]


def test_watching_shows_the_flight(flights: Flights) -> None:
    """SYS-ROS-001: the live truth is the logged one, and the fault shows."""
    truth = flights.jump.truth
    plane = Plane(truth[0].lat_deg, truth[0].lon_deg)
    assert {live.fault for live in flights.seen} == {"", "gps-jump"}
    for live in flights.seen[1000::500]:
        logged = min(truth, key=lambda t: abs(t.t_s - live.t_s))
        a = plane.point(logged.lat_deg, logged.lon_deg)
        b = plane.point(live.truth.lat_deg, live.truth.lon_deg)
        assert math.dist(a, b) < 5
        assert live.truth.height_m == pytest.approx(logged.height_m, abs=2)


def test_gps_loss_in_wind(flights: Flights) -> None:
    """SYS-SCN-003: another wind than asked for would be INVALID. ArduPlane's 5 s must fail."""
    result = grade(flights.windy, LOSS, 0.0)
    assert result.verdict is Verdict.PASS, result.reason
    assert isinstance(LOSS.test, GpsLossCase)
    hasty = replace(LOSS.test, limits=replace(LOSS.test.limits, noticed_s=5))
    result = grade(flights.windy, replace(LOSS, test=hasty), 0.0)
    assert result.verdict is Verdict.FAIL
    assert result.reason == "broke: GPS loss noticed after, s"


def test_wind_does_not_push_the_parked_aircraft(flights: Flights) -> None:
    """It did, and PX4 sometimes refused to arm (D-030)."""
    truth = flights.windy.truth
    takeoff = next(m.t_s for m in flights.windy.modes if m.text == Mode.TAKEOFF)
    plane = Plane(truth[0].lat_deg, truth[0].lon_deg)
    parked = [plane.point(t.lat_deg, t.lon_deg) for t in truth if t.t_s < takeoff]
    assert parked
    assert max(math.hypot(*p) for p in parked) < 1


def test_frozen_simulator_is_a_silent_link(tmp_path: Path) -> None:
    """SYS-LNK-002."""
    with Px4(tmp_path / "run", instance=242) as plane:
        process = plane._sitl.process
        process.send_signal(signal.SIGSTOP)
        try:
            with pytest.raises(LinkSilentError):
                plane.wait_until(plane.state().t_s + 100)
        finally:
            process.send_signal(signal.SIGCONT)


def test_used_run_folder_port_and_instance_are_refused(tmp_path: Path) -> None:
    """SYS-SCN-001: no state from an earlier run, and never another simulator."""
    (tmp_path / "old").write_text("")
    with pytest.raises(RigError, match="not empty"):
        Sitl(tmp_path, instance=243)
    with pytest.raises(RigError, match="instance 251"):
        Sitl(tmp_path / "b", instance=251)
    with Px4(tmp_path / "a", instance=243), pytest.raises(RigError, match="in use"):
        Sitl(tmp_path / "c", instance=243)
