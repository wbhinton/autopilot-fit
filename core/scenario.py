"""Scenario files: what to fly, and the limits to grade it by.

An unknown or missing key is an error: a misspelt limit must not quietly
become a default.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

from core.autopilot import GpsJump
from core.grade import CruiseLimits, JumpCase, JumpLimits


class ScenarioError(Exception):
    """The scenario file cannot be used."""


@dataclass(frozen=True, slots=True)
class Scenario:
    id: str
    title: str
    requirements: tuple[str, ...]
    takeoff_height_m: float
    settle_s: float  # after the mode change, before anything is measured
    test: CruiseLimits | JumpCase
    start_bearings_deg: tuple[float, ...] = ()  # a jump test flies once from each


def load_scenario(path: Path) -> Scenario:
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
        cruise, jump = data.pop("cruise", None), data.pop("gps_jump", None)
        if (cruise is None) == (jump is None):
            raise ScenarioError("needs one of [cruise] and [gps_jump]")
        test = _exact(CruiseLimits, cruise) if jump is None else _jump(jump)
        bearings = tuple(data.pop("start_bearings_deg", ()))
        if bool(bearings) != (jump is not None):
            raise ScenarioError("start_bearings_deg goes with [gps_jump], and only there")
        requirements = tuple(data.pop("requirements", ()))
        if not requirements:
            raise ScenarioError("names no requirement")
        return Scenario(**data, requirements=requirements, test=test, start_bearings_deg=bearings)
    except (ScenarioError, TypeError, OSError, tomllib.TOMLDecodeError) as error:
        raise ScenarioError(f"{path}: {error}") from error


def _jump(table: dict[str, Any]) -> JumpCase:
    limits = _exact(JumpLimits, table.pop("limits", {}))
    duration_s = table.pop("duration_s", None)
    if duration_s is None:
        raise ScenarioError("[gps_jump] needs duration_s")
    return JumpCase(GpsJump(**table), duration_s, limits)


def _exact[T](kind: type[T], table: dict[str, Any]) -> T:
    """Build a dataclass from a table with exactly its fields, defaults included."""
    wanted = {f.name for f in fields(kind)}  # type: ignore[arg-type]
    if wanted != table.keys():
        raise ScenarioError(f"{kind.__name__}: check {sorted(wanted ^ table.keys())}")
    return kind(**table)
