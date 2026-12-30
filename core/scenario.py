"""Scenario files: what to fly, and the limits to grade it by.

An unknown or missing key is an error: a misspelt limit must not quietly
become a default.
"""

from __future__ import annotations

import tomllib
from collections.abc import Callable
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

from core.autopilot import CALM, GpsJump, RcLoss, RcSignal, Waypoint, Wind
from core.grade import (
    CruiseLimits,
    GpsLossCase,
    GpsLossLimits,
    JumpCase,
    JumpLimits,
    MissionCase,
    MissionLimits,
    RcLossCase,
    RcLossLimits,
)

Test = CruiseLimits | GpsLossCase | JumpCase | MissionCase | RcLossCase


class ScenarioError(Exception):
    """The scenario file cannot be used."""


@dataclass(frozen=True, slots=True)
class Scenario:
    id: str
    title: str
    requirements: tuple[str, ...]
    takeoff_height_m: float
    settle_s: float  # after the mode change, before anything is measured
    test: Test
    start_bearings_deg: tuple[float, ...] = ()  # a loiter test flies once from each
    wind: Wind = CALM  # from the takeoff on


def load_scenario(path: Path) -> Scenario:
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
        kinds = [kind for kind in TESTS if kind in data]
        if len(kinds) != 1:
            raise ScenarioError(f"needs one of {', '.join(f'[{kind}]' for kind in TESTS)}")
        test = TESTS[kinds[0]](data.pop(kinds[0]))
        bearings = tuple(data.pop("start_bearings_deg", ()))
        if bool(bearings) != isinstance(test, GpsLossCase | JumpCase):
            raise ScenarioError("start_bearings_deg goes with a loiter test, and only there")
        wind = _exact(Wind, data.pop("wind")) if "wind" in data else CALM
        requirements = tuple(data.pop("requirements", ()))
        if not requirements:
            raise ScenarioError("names no requirement")
        return Scenario(
            **data,
            requirements=requirements,
            test=test,
            start_bearings_deg=bearings,
            wind=wind,
        )
    except (ScenarioError, TypeError, ValueError, OSError) as error:
        raise ScenarioError(f"{path}: {error}") from error


def _gps_loss(table: dict[str, Any]) -> GpsLossCase:
    limits = _exact(GpsLossLimits, table.pop("limits", {}))
    shift = table.pop("wind_at_loss", None)
    wind = None if shift is None else _exact(Wind, shift)
    return GpsLossCase(**table, limits=limits, wind_at_loss=wind)


def _mission(table: dict[str, Any]) -> MissionCase:
    limits = _exact(MissionLimits, table.pop("limits", {}))
    waypoints = tuple(_exact(Waypoint, w) for w in table.pop("waypoints", ()))
    if table or not waypoints:
        raise ScenarioError("[mission] needs waypoints, and only that")
    return MissionCase(waypoints, limits)


def _rc_loss(table: dict[str, Any]) -> RcLossCase:
    limits = _exact(RcLossLimits, table.pop("limits", {}))
    if table.keys() != {"signal", "loiter_radius_m"}:
        raise ScenarioError("[rc_loss] needs signal and loiter_radius_m, and only those")
    return RcLossCase(table["loiter_radius_m"], RcLoss(RcSignal(table["signal"])), limits)


def _jump(table: dict[str, Any]) -> JumpCase:
    limits = _exact(JumpLimits, table.pop("limits", {}))
    if not table:
        raise ScenarioError("[gps_jump] is missing")
    jump = GpsJump(table.pop("north_m", 0.0), table.pop("east_m", 0.0))
    return JumpCase(**table, jump=jump, limits=limits)


def _exact[T](kind: type[T], table: dict[str, Any]) -> T:
    """Build a dataclass from a table with exactly its fields, defaults included."""
    wanted = {f.name for f in fields(kind)}  # type: ignore[arg-type]
    if wanted != table.keys():
        raise ScenarioError(f"{kind.__name__}: check {sorted(wanted ^ table.keys())}")
    return kind(**table)


TESTS: dict[str, Callable[[dict[str, Any]], Test]] = {
    "cruise": lambda table: _exact(CruiseLimits, table),
    "gps_jump": _jump,
    "gps_loss": _gps_loss,
    "mission": _mission,
    "rc_loss": _rc_loss,
}
