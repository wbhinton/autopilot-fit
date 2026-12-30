"""The report of a test run: the spread of every check, then every flight."""

from __future__ import annotations

from collections import Counter
from collections.abc import Sequence
from typing import NamedTuple

from core.grade import Check, Grade, Verdict


class Flight(NamedTuple):
    test: str  # the scenario and its starting point: repeats share it
    name: str
    requirements: tuple[str, ...]
    grade: Grade


class Spread(NamedTuple):
    """One check over the repeats of a test."""

    name: str
    lowest: float
    highest: float
    limit: float
    upper: bool  # the limit is a maximum

    @property
    def worst(self) -> float:
        return self.highest if self.upper else self.lowest


def spreads(grades: Sequence[Grade]) -> list[Spread]:
    """Over the graded flights only: the others have no checks, or not all of them."""
    by_name: dict[str, list[Check]] = {}
    for grade in grades:
        if grade.verdict in (Verdict.PASS, Verdict.FAIL):
            for check in grade.checks:
                by_name.setdefault(check.name, []).append(check)
    return [
        Spread(
            name,
            min(c.value for c in checks),
            max(c.value for c in checks),
            checks[0].limit,
            checks[0].upper,
        )
        for name, checks in by_name.items()
    ]


def verdicts(grades: Sequence[Grade]) -> str:
    counts = Counter(g.verdict for g in grades)
    return ", ".join(f"{counts[v]} {v}" for v in Verdict if counts[v])


def report(flights: Sequence[Flight], commit: str, autopilot: str) -> str:
    tests: dict[str, list[Grade]] = {}
    for flight in flights:
        tests.setdefault(flight.test, []).append(flight.grade)
    lines = [
        f"# Test run of {autopilot}, commit {commit}",
        "",
        f"{len(flights)} flights: {verdicts([f.grade for f in flights])}",
        "",
        "## Tests",
        "",
        "| Test | Verdicts | Check | Lowest | Highest | Limit |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for test, grades in tests.items():
        rows = spreads(grades)
        if not rows:
            lines.append(f"| {test} | {verdicts(grades)} | | | | |")
        for i, s in enumerate(rows):
            first = f"{test} | {verdicts(grades)}" if i == 0 else " | "
            bound = "at most" if s.upper else "at least"
            lines.append(
                f"| {first} | {s.name} | {s.lowest:.2f} | {s.highest:.2f} | {bound} {s.limit:g} |"
            )
    lines += [
        "",
        "## Flights",
        "",
        "| Flight | Requirements | Verdict | Reason |",
        "| --- | --- | --- | --- |",
    ]
    for f in flights:
        reason = f.grade.reason.replace("|", "/").replace("\n", " ")
        lines.append(f"| {f.name} | {', '.join(f.requirements)} | {f.grade.verdict} | {reason} |")
    return "\n".join(lines) + "\n"
