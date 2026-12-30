"""Fly and grade scenarios, several at a time (SYS-SCN-002, SYS-LOG-001).

Run: ``pixi run fly`` for every scenario, or ``pixi run fly scenarios/tc-000.toml ...``
With ``--smoke``: one flight per scenario, as in GitHub Actions.

Each flight has its own process, port and folder, and a failed one does not stop
the others. Everything goes to ``runs/<time>/``: ``summary.md``, and per flight
the scenario, ``result.json``, ``parameters.json`` and the simulator's own files.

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
from collections.abc import Callable, Sequence
from concurrent.futures import ProcessPoolExecutor
from contextlib import AbstractContextManager
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

from adapters.ardupilot.autopilot import ArduPlane
from core.autopilot import Autopilot, RigError
from core.fly import fly, grade
from core.grade import Grade, Verdict, grade_error
from core.scenario import Scenario, ScenarioError, load_scenario

ROOT = Path(__file__).resolve().parent.parent
Pilot = Callable[[Path, int, int], AbstractContextManager[Autopilot]]


@dataclass(frozen=True, slots=True)
class Job:
    scenario: Scenario
    source: Path
    start_bearing_deg: float | None

    @property
    def name(self) -> str:
        if self.start_bearing_deg is None:
            return self.scenario.id
        return f"{self.scenario.id}-{self.start_bearing_deg:03.0f}"


def plan(paths: Sequence[Path], smoke: bool = False) -> list[Job]:
    """All flights of these scenarios, or for a smoke run only the first of each."""
    jobs = []
    for path in paths:
        scenario = load_scenario(path)
        starts = scenario.start_bearings_deg or (None,)
        jobs += [Job(scenario, path, b) for b in (starts[:1] if smoke else starts)]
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
    job: Job, folder: Path, instance: int, speedup: int, commit: str, pilot: Pilot
) -> Grade:
    """Fly one job. Whatever goes wrong becomes its verdict."""
    folder.mkdir(parents=True)
    shutil.copy(job.source, folder / "scenario.toml")
    version = ""
    try:
        with pilot(folder / "sim", instance, speedup) as autopilot:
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
    print(f"{job.name:12} {result.verdict:8} {result.reason}", flush=True)
    return result


def run_jobs(
    jobs: Sequence[Job], folder: Path, parallel: int, speedup: int, pilot: Pilot = ArduPlane
) -> list[Grade]:
    commit = our_commit()

    folder.mkdir(parents=True)
    # Processes, not threads: reading one flight's log would stall the others' fault timing.
    with ProcessPoolExecutor(parallel) as pool:
        flights = [
            pool.submit(run_job, job, folder / job.name, i, speedup, commit, pilot)
            for i, job in enumerate(jobs)
        ]
        results = [flight.result() for flight in flights]
    (folder / "summary.md").write_text(summary(jobs, results, commit))
    return results


def summary(jobs: Sequence[Job], results: Sequence[Grade], commit: str) -> str:
    lines = [
        f"# Test run, commit {commit}",
        "",
        "| Flight | Requirements | Verdict | Reason | Checks: value (limit) |",
        "| --- | --- | --- | --- | --- |",
    ]
    for job, result in zip(jobs, results, strict=True):
        checks = "; ".join(f"{c.name}: {c.value:.1f} ({c.limit:g})" for c in result.checks)
        needs = ", ".join(job.scenario.requirements)
        reason = result.reason.replace("|", "/").replace("\n", " ")
        lines.append(f"| {job.name} | {needs} | {result.verdict} | {reason} | {checks} |")
    return "\n".join(lines) + "\n"


def exit_code(results: Sequence[Grade]) -> int:
    verdicts = {r.verdict for r in results}
    if verdicts & {Verdict.INVALID, Verdict.ERROR}:
        return 2
    return 1 if Verdict.FAIL in verdicts else 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Fly and grade scenarios.")
    parser.add_argument("scenarios", nargs="*", type=Path, help="default: all of scenarios/")
    parser.add_argument("--jobs", type=int, default=min(8, max(1, (os.cpu_count() or 2) // 2)))
    parser.add_argument("--speedup", type=int, default=6, help="simulator speed")
    parser.add_argument("--smoke", action="store_true", help="one flight per scenario")
    args = parser.parse_args(argv)
    try:
        jobs = plan(args.scenarios or sorted((ROOT / "scenarios").glob("*.toml")), args.smoke)
    except ScenarioError as error:
        parser.error(str(error))
    folder = ROOT / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S")
    results = run_jobs(jobs, folder, args.jobs, args.speedup)
    print(f"{sum(r.verdict is Verdict.PASS for r in results)} of {len(results)} PASS: {folder}")
    return exit_code(results)


if __name__ == "__main__":
    sys.exit(main())
