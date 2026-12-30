"""Turn ArduPlane's onboard log into a ``Recording`` (D-014)."""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from pathlib import Path
from typing import Any

from pymavlink import DFReader

from adapters.ardupilot.faults import FAULT_NAMES, NORMAL
from adapters.ardupilot.modes import mode_name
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

RC_FAILSAFE_MESSAGE = "Throttle failsafe on"  # sent for missing pulses too
CONFIGURED = ("ROLL_LIMIT_DEG", "AIRSPEED_MIN", "RC_FS_TIMEOUT", "FS_LONG_TIMEOUT")
FIX_3D = 3  # GPS.Status
USING_GPS = 1 << 13  # in XKF4.SS, nav_filter_status
TYPES = ("SIM", "SIM2", "GPS", "XKF4", "POS", "MODE", "MSG", "PARM", "VER")


def read_log(path: Path) -> Recording:
    return to_recording(_messages(path))


def _messages(path: Path) -> Iterator[Any]:
    reader = DFReader.DFReader_binary(str(path))
    try:
        while (message := reader.recv_match(type=list(TYPES))) is not None:
            yield message
    finally:
        reader.close()


def to_recording(messages: Iterable[Any]) -> Recording:
    version = ""
    parameters: dict[str, float] = {}
    truth: list[Truth] = []
    airspeed: list[Airspeed] = []
    raw_gps: list[Position] = []
    gps_in_use: list[Flag] = []
    estimate: list[Position] = []
    modes: list[Event] = []
    texts: list[Event] = []
    faults: list[FaultInterval] = []
    ground_m: float | None = None
    values = dict(NORMAL)
    started: dict[str, float] = {}

    for m in messages:
        t = m.TimeUS / 1e6
        match m.get_type():
            case "SIM":
                ground_m = m.Alt if ground_m is None else ground_m
                height = m.Alt - ground_m
                truth.append(Truth(t, m.Lat, m.Lng, height, m.Roll, m.Pitch, m.Yaw))
            case "SIM2":
                airspeed.append(Airspeed(t, m.As))
            case "GPS" if m.I == 0 and m.Status >= FIX_3D:
                raw_gps.append(Position(t, m.Lat, m.Lng))
            case "XKF4" if m.C == m.PI:  # the estimator core in charge
                using = bool(int(m.SS) & USING_GPS)
                if not gps_in_use or gps_in_use[-1].on != using:
                    gps_in_use.append(Flag(t, using))
            case "POS":
                estimate.append(Position(t, m.Lat, m.Lng))
            case "MODE":
                modes.append(Event(t, mode_name(m.ModeNum)))
            case "MSG":
                texts.append(Event(t, m.Message))
            case "VER":
                version = m.FWS
            case "PARM":
                parameters.setdefault(m.Name, m.Value)
                if (fault := FAULT_NAMES.get(m.Name)) is not None:
                    values[m.Name] = m.Value
                    on = any(v != NORMAL[n] for n, v in values.items() if FAULT_NAMES[n] == fault)
                    if on:
                        started.setdefault(fault, t)
                    elif fault in started:
                        faults.append(FaultInterval(fault, started.pop(fault), t))
    faults += [FaultInterval(fault, t, None) for fault, t in started.items()]
    if not (version and truth and airspeed and raw_gps and estimate):
        raise RigError("the onboard log has no version, truth, raw GPS or estimate")
    if missing := set(CONFIGURED) - parameters.keys():
        raise RigError(f"the onboard log has no {sorted(missing)}")
    roll_limit, min_airspeed, rc_timeout, return_timeout = (parameters[n] for n in CONFIGURED)
    return Recording(
        version=version,
        parameters=parameters,
        roll_limit_deg=roll_limit,
        min_airspeed_ms=min_airspeed,
        rc_timeout_s=rc_timeout,
        return_timeout_s=return_timeout,
        truth=tuple(truth),
        true_airspeed=tuple(airspeed),
        raw_gps=tuple(raw_gps),
        gps_in_use=tuple(gps_in_use),
        estimate=tuple(estimate),
        modes=tuple(modes),
        messages=tuple(texts),
        rc_failsafes_s=tuple(m.t_s for m in texts if m.text == RC_FAILSAFE_MESSAGE),
        faults=tuple(faults),
    )
