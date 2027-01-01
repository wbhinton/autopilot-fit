"""The adapter flying the real simulator, at two speeds side by side.

Checks the rig, not the autopilot: TC-202's limits belong to the grader.
"""

import itertools
import json
import math
import signal
import socket
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path
from typing import NamedTuple

import pytest

from adapters.ardupilot.autopilot import ArduPlane, ArduPlaneJsbsim
from adapters.ardupilot.faults import METRES_PER_DEG
from adapters.ardupilot.sitl import HOME_LAT_DEG, Sitl
from core.autopilot import (
    GpsJump,
    LinkSilentError,
    Mode,
    Position,
    Recording,
    RigError,
    Truth,
    Wind,
)
from core.grade import Verdict
from runner.live import HOST
from runner.run import ROOT, plan, run_job

pytestmark = pytest.mark.sitl
JUMP = GpsJump(east_m=50)
SPEEDUPS = (4, 8)


class Flight(NamedTuple):
    recording: Recording
    start_s: float  # when we asked for the fault, live
    stop_s: float


def fly(run_dir: Path, speedup: int) -> Flight:
    with ArduPlane(run_dir, instance=240 + speedup, speedup=speedup) as plane:
        plane.takeoff(100)
        plane.set_mode(Mode.LOITER)
        start = plane.state().t_s + 60
        plane.wait_until(start)
        plane.start_fault(JUMP)
        plane.wait_until(start + 5)
        plane.stop_fault(JUMP)
        plane.wait_until(start + 20)
        plane.set_mode(Mode.CRUISE)
        plane.wait_until(start + 25)
        return Flight(plane.finish(), start, start + 5)


@pytest.fixture(scope="module")
def flights(tmp_path_factory: pytest.TempPathFactory) -> list[Flight]:
    root = tmp_path_factory.mktemp("sitl")
    with ThreadPoolExecutor() as pool:
        return list(pool.map(lambda s: fly(root / f"x{s}", s), SPEEDUPS))


def metres(a: Position | Truth, b: Position | Truth) -> float:
    north = (a.lat_deg - b.lat_deg) * METRES_PER_DEG
    east = (a.lon_deg - b.lon_deg) * METRES_PER_DEG * math.cos(math.radians(HOME_LAT_DEG))
    return math.hypot(north, east)


def gps_error(flight: Flight, start_s: float, end_s: float) -> list[float]:
    truth = flight.recording.truth
    return [
        metres(g, min(truth, key=lambda t: abs(t.t_s - g.t_s)))
        for g in flight.recording.raw_gps
        if start_s <= g.t_s <= end_s
    ]


def test_fault_times_are_met_on_simulation_time(flights: list[Flight]) -> None:
    """SYS-FLT-001 and SYS-LNK-004: live time and log time are the same clock."""
    for flight in flights:
        (fault,) = flight.recording.faults
        assert fault.start_s == pytest.approx(flight.start_s, abs=0.2)
        assert fault.end_s == pytest.approx(flight.stop_s, abs=0.2)


def test_jump_reaches_the_raw_gps_and_not_the_truth(flights: list[Flight]) -> None:
    """SYS-FLT-002."""
    for flight in flights:
        during = gps_error(flight, flight.start_s + 1, flight.stop_s - 0.5)
        assert during and min(during) > 40
        assert max(gps_error(flight, flight.start_s - 20, flight.start_s - 1)) < 10
        truth = flight.recording.truth
        steps = [metres(a, b) for a, b in itertools.pairwise(truth)]
        assert max(steps) < 5


def test_records_the_autopilots_view(flights: list[Flight]) -> None:
    """SYS-GRD-002, and our own parameters on top of the stock ones (D-013)."""
    for flight in flights:
        recording = flight.recording
        assert recording.version.startswith("ArduPlane V4.7.3")
        assert recording.parameters["ROLL_LIMIT_DEG"] == 45
        assert [m.text for m in recording.modes] == [Mode.TAKEOFF, Mode.LOITER, Mode.CRUISE]
        assert any("DCM active" in m.text for m in recording.messages)


def test_simulator_speed_does_not_change_the_flight(flights: list[Flight]) -> None:
    """SYS-LNK-004."""
    peaks = [
        max(abs(t.roll_deg) for t in f.recording.truth if f.start_s <= t.t_s <= f.start_s + 20)
        for f in flights
    ]
    assert peaks[0] == pytest.approx(peaks[1], abs=3)


def test_frozen_simulator_is_a_silent_link(tmp_path: Path) -> None:
    """SYS-LNK-002."""
    with ArduPlane(tmp_path / "run", instance=250) as plane:
        process = plane._sitl.process
        process.send_signal(signal.SIGSTOP)
        try:
            with pytest.raises(LinkSilentError):
                plane.wait_until(plane.state().t_s + 100)
        finally:
            process.send_signal(signal.SIGCONT)


def test_used_run_folder_and_port_are_refused(tmp_path: Path) -> None:
    """SYS-SCN-001: no state from an earlier run, and never another simulator."""
    (tmp_path / "old").write_text("")
    with pytest.raises(RigError, match="not empty"):
        Sitl(tmp_path, instance=251)
    with ArduPlane(tmp_path / "a", instance=251), pytest.raises(RigError, match="in use"):
        Sitl(tmp_path / "b", instance=251)


def test_instance_that_would_wrap_round_is_refused(tmp_path: Path) -> None:
    with pytest.raises(RigError, match="instance 256"):
        Sitl(tmp_path, instance=256)


def test_watching_does_not_change_the_verdict(tmp_path: Path) -> None:
    """SYS-ROS-002: not watched, watched by a stuck listener, and by nobody."""
    (job,) = plan([ROOT / "scenarios" / "tc-202a.toml"], smoke=True)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as stuck:
        stuck.bind((HOST, 0))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as gone:
            gone.bind((HOST, 0))
            nobody = gone.getsockname()[1]
        ports = {"off": None, "stuck": stuck.getsockname()[1], "nobody": nobody}
        with ProcessPoolExecutor(3) as pool:
            flights = [
                pool.submit(run_job, job, tmp_path / n, 252 + i, 6, "", ArduPlane, False, port)
                for i, (n, port) in enumerate(ports.items())
            ]
            off, *watched = [f.result() for f in flights]
        assert json.loads(stuck.recv(65535))["kind"] == "flight"
    assert off.verdict is Verdict.PASS, off.reason
    for grade in watched:
        assert grade.verdict is off.verdict, grade.reason
        assert [c.name for c in grade.checks] == [c.name for c in off.checks]


def test_jsbsim_flies_the_rig_check(tmp_path: Path) -> None:
    """SYS-FDM-001: the same adapter and grader, with the FPV31 in JSBSim."""
    (job,) = plan([ROOT / "scenarios" / "jsbsim" / "tc-000.toml"], smoke=True)
    flight = run_job(job, tmp_path / "run", 255, 6, "", ArduPlaneJsbsim, False, None)
    assert flight.verdict is Verdict.PASS, flight.reason


def test_jsbsim_refuses_wind_and_stops_with_its_physics(tmp_path: Path) -> None:
    """SYS-FDM-002: nothing is graded in another wind, or without an aircraft."""
    with ArduPlaneJsbsim(tmp_path / "run", instance=249) as plane:
        with pytest.raises(RigError, match="no wind"):
            plane.set_wind(Wind(speed_ms=5, from_deg=270, turbulence_ms=0))
        physics = plane._sitl.physics
        assert physics is not None
        physics.kill()
        physics.wait()
        with pytest.raises(RigError, match="stopped"):
            plane.wait_until(plane.state().t_s + 100)
