"""Turn ArduPlane's onboard log into a ``Recording`` (D-014)."""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from pathlib import Path
from typing import Any

from pymavlink import DFReader

from adapters.ardupilot.faults import GLITCH_PARAMETERS
from adapters.ardupilot.modes import mode_name
from core.autopilot import (
    Airspeed,
    Event,
    FaultInterval,
    Position,
    Recording,
    RigError,
    Truth,
)

TYPES = ("SIM", "SIM2", "GPS", "POS", "MODE", "MSG", "PARM", "VER")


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
    estimate: list[Position] = []
    modes: list[Event] = []
    texts: list[Event] = []
    faults: list[FaultInterval] = []
    ground_m: float | None = None
    glitch = dict.fromkeys(GLITCH_PARAMETERS, 0.0)
    fault_start: float | None = None

    for m in messages:
        t = m.TimeUS / 1e6
        match m.get_type():
            case "SIM":
                ground_m = m.Alt if ground_m is None else ground_m
                height = m.Alt - ground_m
                truth.append(Truth(t, m.Lat, m.Lng, height, m.Roll, m.Pitch, m.Yaw))
            case "SIM2":
                airspeed.append(Airspeed(t, m.As))
            case "GPS" if m.I == 0:
                raw_gps.append(Position(t, m.Lat, m.Lng))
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
                if m.Name in glitch:
                    glitch[m.Name] = m.Value
                    on = any(glitch.values())
                    if on and fault_start is None:
                        fault_start = t
                    elif not on and fault_start is not None:
                        faults.append(FaultInterval("gps-jump", fault_start, t))
                        fault_start = None
    if fault_start is not None:
        faults.append(FaultInterval("gps-jump", fault_start, None))
    if not (version and truth and airspeed and raw_gps and estimate):
        raise RigError("the onboard log has no version, truth, raw GPS or estimate")
    if missing := {"ROLL_LIMIT_DEG", "AIRSPEED_MIN"} - parameters.keys():
        raise RigError(f"the onboard log has no {sorted(missing)}")
    return Recording(
        version,
        parameters,
        parameters["ROLL_LIMIT_DEG"],
        parameters["AIRSPEED_MIN"],
        tuple(truth),
        tuple(airspeed),
        tuple(raw_gps),
        tuple(estimate),
        tuple(modes),
        tuple(texts),
        tuple(faults),
    )
