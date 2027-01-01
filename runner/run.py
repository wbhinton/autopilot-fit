"""Fly and grade scenarios, several at a time (SYS-SCN-002, SYS-LOG-001).

Run: ``pixi run fly`` for every scenario, or ``pixi run fly scenarios/tc-000.toml ...``
``--autopilot px4`` flies PX4 instead of ArduPlane, with the scenarios of ``scenarios/px4/``.
``--autopilot ardupilot-jsbsim`` flies ArduPlane on the FPV31 in JSBSim, ``scenarios/jsbsim/``.
``--repeat 5`` flies everything five times.
With ``--live`` the ROS 2 node can show and record it (``ros2/node.py``).
With ``--smoke``: one flight per scenario, as in GitHub Actions.

Each flight has its own process, port and folder, and a failed one does not stop
the others. Everything goes to ``runs/<time>-<autopilot>/``: ``summary.md``, and per flight
the scenario, ``result.json`` and ``parameters.json``. The simulator's own files
(``sim/``, about 9 MB) are kept unless the flight passes, or with ``--keep-logs``.

Exit code: 0 all PASS, 1 at least one FAIL, 2 at least one INVALID or ERROR.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import traceback
from collections.abc import Sequence
from concurrent.futures import ProcessPoolExecutor
from contextlib import AbstractContextManager
from dataclasses import asdict, dataclass, replace
from datetime import datetime
from pathlib import Path
from typing import Protocol

from adapters.ardupilot.autopilot import ArduPlane, ArduPlaneJsbsim
from adapters.px4.autopilot import Px4
from core.autopilot import Autopilot, RigError, Watch
from core.fly import fly, grade
from core.grade import Grade, Verdict, grade_error
from core.scenario import Scenario, ScenarioError, load_scenario
from runner.live import PORT, Sender
from runner.summary import Flight, report

ROOT = Path(__file__).resolve().parent.parent
INSTANCES = 200  # reused in a longer run; the adapter tests use 240 and up


class Pilot(Protocol):
    def __call__(
        self, run_dir: Path, instance: int, speedup: int, watch: Watch | None = None
    ) -> AbstractContextManager[Autopilot]: ...


# Each autopilot flies its own scenarios: their aircraft differ (D-029).
AUTOPILOTS: dict[str, tuple[Pilot, Path]] = {
    "ardupilot": (ArduPlane, ROOT / "scenarios"),
    "ardupilot-jsbsim": (ArduPlaneJsbsim, ROOT / "scenarios" / "jsbsim"),
    "px4": (Px4, ROOT / "scenarios" / "px4"),
}


@dataclass(frozen=True, slots=True)
class Job:
    scenario: Scenario
    source: Path
    start_bearing_deg: float | None
    repeat: int | None = None  # from 1, when there are several

    @property
    def test(self) -> str:
        if self.start_bearing_deg is None:
            return self.scenario.id
        return f"{self.scenario.id}-{self.start_bearing_deg:03.0f}"

    @property
    def name(self) -> str:
        return self.test if self.repeat is None else f"{self.test}-r{self.repeat}"


def plan(paths: Sequence[Path], smoke: bool = False, repeat: int = 1) -> list[Job]:
    """All flights of these scenarios, or for a smoke run only the first of each.

    Repeats come round by round, so that a run cut short has flown everything once.
    """
    jobs = []
    for path in paths:
        scenario = load_scenario(path)
        starts = scenario.start_bearings_deg or (None,)
        jobs += [Job(scenario, path, b) for b in (starts[:1] if smoke else starts)]
    if repeat > 1:
        jobs = [replace(job, repeat=n) for n in range(1, repeat + 1) for job in jobs]
    names = [job.name for job in jobs]
    if len(set(names)) != len(names):
        raise ScenarioError(f"two flights have the same name: {sorted(names)}")
    return jobs


def our_commit() -> str:
    def git(*args: str) -> str:
        return subprocess.run(
            ["git", *args], cwd=ROOT, capture_output=True, text=True, check=True
        ).stdout.strip()

    try:
        return git("rev-parse", "HEAD") + ("-dirty" if git("status", "--porcelain") else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def run_job(
    job: Job,
    folder: Path,
    instance: int,
    speedup: int,
    commit: str,
    pilot: Pilot,
    keep_logs: bool = False,
    live_port: int | None = None,
) -> Grade:
    """Fly one job. Whatever goes wrong becomes its verdict."""
    folder.mkdir(parents=True)
    shutil.copy(job.source, folder / "scenario.toml")
    sender = None if live_port is None else Sender(live_port)
    if sender:
        sender.flight(folder.parent.name, job.name)
    version = ""
    try:
        with pilot(
            folder / "sim", instance, speedup, sender.sample if sender else None
        ) as autopilot:
            recording = fly(autopilot, job.scenario, job.start_bearing_deg)
        version = recording.version
        (folder / "parameters.json").write_text(json.dumps(recording.parameters, indent=1))
        result = grade(recording, job.scenario, job.start_bearing_deg)
    except RigError as error:
        result = grade_error(error)
    except Exception as error:  # a defect of ours must not stop the suite, nor hide
        (folder / "traceback.txt").write_text(traceback.format_exc())
        result = Grade(Verdict.ERROR, f"{type(error).__name__}: {error}")
    details = {
        "test": job.scenario.id,
        "requirements": job.scenario.requirements,
        "start_bearing_deg": job.start_bearing_deg,
        "speedup": speedup,
        "seed": None,  # nothing of ours is random
        "autopilot": version,
        "commit": commit,
        **asdict(result),
    }
    (folder / "result.json").write_text(json.dumps(details, indent=1))
    if result.verdict is Verdict.PASS and not keep_logs:
        shutil.rmtree(folder / "sim", ignore_errors=True)
    if sender:
        sender.verdict(result)
    print(f"{job.name:15} {result.verdict:8} {result.reason}", flush=True)
    return result


def run_jobs(
    jobs: Sequence[Job],
    folder: Path,
    parallel: int,
    speedup: int,
    pilot: Pilot = ArduPlane,
    keep_logs: bool = False,
    live_port: int | None = None,
) -> list[Grade]:
    commit = our_commit()
    folder.mkdir(parents=True)
    # Processes, not threads: reading one flight's log would stall the others' fault timing.
    with ProcessPoolExecutor(parallel) as pool:
        futures = [
            pool.submit(
                run_job,
                job,
                folder / job.name,
                i % INSTANCES,
                speedup,
                commit,
                pilot,
                keep_logs,
                live_port,
            )
            for i, job in enumerate(jobs)
        ]
        results = [future.result() for future in futures]
    flights = [
        Flight(job.test, job.name, job.scenario.requirements, result)
        for job, result in zip(jobs, results, strict=True)
    ]
    (folder / "summary.md").write_text(report(flights, commit, getattr(pilot, "__name__", "?")))
    return results


def exit_code(results: Sequence[Grade]) -> int:
    verdicts = {r.verdict for r in results}
    if verdicts & {Verdict.INVALID, Verdict.ERROR}:
        return 2
    return 1 if Verdict.FAIL in verdicts else 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Fly and grade scenarios.")
    parser.add_argument("scenarios", nargs="*", type=Path, help="default: all of this autopilot")
    parser.add_argument("--autopilot", choices=AUTOPILOTS, default="ardupilot")
    parser.add_argument("--jobs", type=int, default=min(8, max(1, (os.cpu_count() or 2) // 2)))
    parser.add_argument("--speedup", type=int, default=6, help="simulator speed")
    parser.add_argument("--repeat", type=int, default=1, help="fly everything this often")
    parser.add_argument("--keep-logs", action="store_true", help="also of flights that pass")
    parser.add_argument(
        "--live", action="store_true", help="copy to the ROS 2 node, one flight at a time"
    )
    parser.add_argument("--smoke", action="store_true", help="one flight per scenario")
    args = parser.parse_args(argv)
    pilot, scenarios = AUTOPILOTS[args.autopilot]
    try:
        jobs = plan(args.scenarios or sorted(scenarios.glob("*.toml")), args.smoke, args.repeat)
    except ScenarioError as error:
        parser.error(str(error))
    started = datetime.now().strftime("%Y%m%d-%H%M%S")
    folder = ROOT / "runs" / f"{started}-{args.autopilot}"
    results = run_jobs(
        jobs,
        folder,
        1 if args.live else args.jobs,
        args.speedup,
        pilot,
        keep_logs=args.keep_logs,
        live_port=PORT if args.live else None,
    )
    print(f"{sum(r.verdict is Verdict.PASS for r in results)} of {len(results)} PASS: {folder}")
    return exit_code(results)


if __name__ == "__main__":
    sys.exit(main())
