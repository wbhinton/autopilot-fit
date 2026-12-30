"""Turn PX4's onboard log into a ``Recording`` (D-014, D-028)."""

from __future__ import annotations

import bisect
import math
import re
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

from pyulog import ULog

from adapters.px4.faults import FAULT_NAMES, NORMAL, SMALLEST_M
from adapters.px4.modes import nav_state_name
from core.autopilot import (
    Airspeed,
    Event,
    FaultInterval,
    Flag,
    Position,
    Recording,
    RigError,
    Truth,
)

POSITION, ATTITUDE, VELOCITY = (
    f"vehicle_{what}_groundtruth" for what in ("global_position", "attitude", "local_position")
)
RAW_GPS, ESTIMATE = "vehicle_gps_position", "vehicle_global_position"
STATUS, ESTIMATOR = "vehicle_status", "estimator_status_flags"
TOPICS = (POSITION, ATTITUDE, VELOCITY, RAW_GPS, ESTIMATE, STATUS, ESTIMATOR)
CONFIGURED = ("FW_R_LIM", "FW_AIRSPD_MIN", "COM_RC_LOSS_T", "COM_FAIL_ACT_T")
WIND_NORTH, WIND_EAST = "SIH_WIND_N", "SIH_WIND_E"  # where it comes from, m/s
FIX_3D = 3
EVERY = 4  # of the 100 Hz attitude
LONGEST_STEP_S = 0.3  # between two true positions, to fill in what lies between
COLOUR = re.compile(r"\x1b\[[0-9;]*m")

Topic = Mapping[str, Sequence[Any]]


def read_log(path: Path) -> Recording:
    log = ULog(str(path), list(TOPICS))
    topics = {d.name: d.data for d in reversed(log.data_list)}  # the first of several wins
    return to_recording(
        topics,
        log.msg_info_dict,
        log.initial_parameters,
        log.changed_parameters,
        [(m.timestamp, m.message) for m in log.logged_messages],
    )


def to_recording(
    topics: Mapping[str, Topic],
    info: Mapping[str, Any],
    parameters: Mapping[str, float],
    changes: Sequence[tuple[int, str, float]],
    texts: Sequence[tuple[int, str]],
) -> Recording:
    if missing := set(TOPICS) - topics.keys():
        raise RigError(f"the onboard log has no {sorted(missing)}")
    if missing := {*CONFIGURED, *NORMAL, WIND_NORTH, WIND_EAST} - parameters.keys():
        raise RigError(f"the onboard log has no {sorted(missing)}")
    gps, estimate = topics[RAW_GPS], topics[ESTIMATE]
    roll_limit, min_airspeed, rc_timeout, return_timeout = (
        float(parameters[n]) for n in CONFIGURED
    )
    return Recording(
        version=_version(info),
        parameters={n: float(v) for n, v in parameters.items()},
        roll_limit_deg=roll_limit,
        min_airspeed_ms=min_airspeed,
        rc_timeout_s=rc_timeout,
        return_timeout_s=return_timeout,
        truth=_truth(topics[POSITION], topics[ATTITUDE]),
        true_airspeed=_airspeed(topics[VELOCITY], parameters, changes),
        raw_gps=tuple(
            Position(t, float(lat), float(lon))
            for t, lat, lon, fix in zip(
                _times(gps),
                gps["latitude_deg"],
                gps["longitude_deg"],
                gps["fix_type"],
                strict=True,
            )
            if fix >= FIX_3D
        ),
        gps_in_use=tuple(Flag(t, bool(on)) for t, on in _changes(topics[ESTIMATOR], "cs_gnss_pos")),
        estimate=tuple(
            Position(t, float(lat), float(lon))
            for t, lat, lon in zip(
                _times(estimate)[::EVERY],
                estimate["lat"][::EVERY],
                estimate["lon"][::EVERY],
                strict=True,
            )
        ),
        modes=tuple(
            Event(t, nav_state_name(int(n))) for t, n in _changes(topics[STATUS], "nav_state")
        ),
        messages=tuple(Event(t / 1e6, COLOUR.sub("", text).strip()) for t, text in texts),
        rc_failsafes_s=(),  # no PX4 test loses the RC link yet
        faults=_faults(parameters, changes),
    )


def _times(topic: Topic) -> list[float]:
    return [float(t) / 1e6 for t in topic["timestamp"]]


def _changes(topic: Topic, field: str) -> list[tuple[float, Any]]:
    """The first value, and each new one."""
    found: list[tuple[float, Any]] = []
    for t, value in zip(_times(topic), topic[field], strict=True):
        if not found or found[-1][1] != value:
            found.append((t, value))
    return found


def _version(info: Mapping[str, Any]) -> str:
    release = int(info["ver_sw_release"])
    major, minor, patch = (release >> shift & 0xFF for shift in (24, 16, 8))
    return f"PX4 v{major}.{minor}.{patch} ({info['ver_sw'][:10]})"


def _truth(position: Topic, attitude: Topic) -> tuple[Truth, ...]:
    """Attitude comes more often than position, which is filled in between."""
    places = list(
        zip(
            _times(position),
            *([float(v) for v in position[f]] for f in ("lat", "lon", "alt")),
            strict=True,
        )
    )
    times = [p[0] for p in places]
    ground = places[0][3]
    truth = []
    quaternions = zip(*(attitude[f"q[{i}]"][::EVERY] for i in range(4)), strict=True)
    for t, q in zip(_times(attitude)[::EVERY], quaternions, strict=True):
        i = bisect.bisect_right(times, t)
        if not 0 < i < len(places) or times[i] - times[i - 1] > LONGEST_STEP_S:
            continue  # nothing true to say: the grader sees the gap
        a, b = places[i - 1], places[i]
        part = (t - a[0]) / (b[0] - a[0])
        lat, lon, alt = (x + (y - x) * part for x, y in zip(a[1:], b[1:], strict=True))
        truth.append(Truth(t, lat, lon, alt - ground, *angles(*map(float, q))))
    return tuple(truth)


def angles(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Roll, pitch and yaw in degrees."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw) % 360


def _airspeed(
    velocity: Topic, parameters: Mapping[str, float], changes: Sequence[tuple[int, str, float]]
) -> tuple[Airspeed, ...]:
    """From the true velocity and the wind set: the logged airspeed is a noisy sensor's."""
    winds = {n: [(0.0, float(parameters[n]))] for n in (WIND_NORTH, WIND_EAST)}
    for t_us, name, value in changes:
        if name in winds:
            winds[name].append((t_us / 1e6, float(value)))

    def wind(name: str, t: float) -> float:
        return next(value for since, value in reversed(winds[name]) if since <= t)

    rows = zip(_times(velocity), velocity["vx"], velocity["vy"], velocity["vz"], strict=True)
    return tuple(
        Airspeed(
            t,
            math.hypot(float(n) + wind(WIND_NORTH, t), float(e) + wind(WIND_EAST, t), float(d)),
        )
        for t, n, e, d in rows
    )


def _faults(
    parameters: Mapping[str, float], changes: Sequence[tuple[int, str, float]]
) -> tuple[FaultInterval, ...]:
    values = {n: float(parameters[n]) for n in FAULT_NAMES}
    faults: list[FaultInterval] = []
    started: dict[str, float] = {}
    for t_us, name, value in changes:
        if name not in FAULT_NAMES:
            continue
        t, fault = t_us / 1e6, FAULT_NAMES[name]
        values[name] = float(value)
        if any(abs(v) > SMALLEST_M for n, v in values.items() if FAULT_NAMES[n] == fault):
            started.setdefault(fault, t)
        elif fault in started:
            faults.append(FaultInterval(fault, started.pop(fault), t))
    return (*faults, *(FaultInterval(fault, t, None) for fault, t in started.items()))
