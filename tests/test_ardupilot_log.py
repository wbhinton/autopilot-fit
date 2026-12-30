"""ArduPilot's log and fault parameters in the core's terms (SYS-GRD-002, SYS-FLT-002)."""

from types import SimpleNamespace
from typing import Any

import pytest

from adapters.ardupilot.faults import EAST, NORMAL, NORTH, RC_FAIL, fault_parameter, jump_parameter
from adapters.ardupilot.onboard_log import to_recording
from core.autopilot import FaultInterval, Flag, GpsJump, GpsLoss, Mode, RcLoss, RcSignal, RigError


def row(kind: str, t: float, **fields: Any) -> SimpleNamespace:
    return SimpleNamespace(get_type=lambda: kind, TimeUS=round(t * 1e6), **fields)


def sim(t: float, alt: float) -> SimpleNamespace:
    return row("SIM", t, Lat=1.0, Lng=2.0, Alt=alt, Roll=3.0, Pitch=4.0, Yaw=5.0)


FLIGHT = [
    row("VER", 0, FWS="ArduPlane V4.7.3"),
    row("PARM", 0, Name=EAST, Value=0.0),
    row("PARM", 0, Name="ROLL_LIMIT_DEG", Value=45.0),
    row("PARM", 0, Name="AIRSPEED_MIN", Value=10.0),
    row("PARM", 0, Name="RC_FS_TIMEOUT", Value=1.0),
    row("PARM", 0, Name="FS_LONG_TIMEOUT", Value=5.0),
    row("MODE", 0, ModeNum=12),
    sim(0, 584.0),
    row("SIM2", 0, As=22.0),
    row("GPS", 0, I=0, Status=6, Lat=1.0, Lng=2.0),
    row("GPS", 0, I=1, Status=6, Lat=9.0, Lng=9.0),
    row("POS", 0, Lat=1.0, Lng=2.0),
    sim(1, 684.0),
]


def test_reads_truth_beside_the_autopilots_view() -> None:
    recording = to_recording(FLIGHT)
    assert [t.height_m for t in recording.truth] == [0.0, 100.0]
    assert len(recording.raw_gps) == 1  # the second receiver is left out
    assert recording.modes[0].text == Mode.LOITER
    assert recording.parameters["ROLL_LIMIT_DEG"] == 45.0
    assert recording.faults == ()


def test_finds_when_a_fault_was_on() -> None:
    # ArduPilot logs each change twice.
    changes = [(10, 5e-4), (10.001, 5e-4), (15, 0.0), (15.001, 0.0), (40, 5e-4)]
    rows = [row("PARM", t, Name=EAST, Value=v) for t, v in changes]
    recording = to_recording([*FLIGHT, *rows])
    assert recording.faults == (
        FaultInterval("gps-jump", 10, 15),
        FaultInterval("gps-jump", 40, None),
    )
    assert recording.parameters[EAST] == 0.0  # the value at arming


def test_log_without_truth_is_a_rig_error() -> None:
    with pytest.raises(RigError):
        to_recording([m for m in FLIGHT if m.get_type() != "SIM"])


def test_jump_in_metres_becomes_degrees() -> None:
    north, north_deg = jump_parameter(GpsJump(north_m=111319.49), 60)
    east, east_deg = jump_parameter(GpsJump(east_m=111319.49), 60)
    assert (north, east) == (NORTH, EAST)
    assert north_deg == pytest.approx(1.0)
    assert east_deg == pytest.approx(2.0)


@pytest.mark.parametrize("jump", [GpsJump(), GpsJump(10, 10)])
def test_diagonal_or_empty_jump_is_refused(jump: GpsJump) -> None:
    with pytest.raises(ValueError):
        jump_parameter(jump, 0)


def test_rc_loss_and_its_failsafe_report() -> None:
    name, value = fault_parameter(RcLoss(RcSignal.LOW_THROTTLE), 0)
    rows = [
        row("PARM", 20, Name=name, Value=value),
        row("MSG", 20.2, Message="Throttle failsafe on"),
        row("MODE", 25, ModeNum=11),
    ]
    recording = to_recording([*FLIGHT, *rows])
    assert name == RC_FAIL
    assert recording.faults == (FaultInterval("rc-loss", 20, None),)
    assert recording.rc_failsafes_s == (20.2,)
    assert recording.modes[-1].text == Mode.RETURN
    assert (recording.rc_timeout_s, recording.return_timeout_s) == (1, 5)


def test_gps_loss_is_missing_fixes_and_an_estimator_without_gps() -> None:
    name, value = fault_parameter(GpsLoss(), 0)
    using, core_1 = 1 << 13, {"C": 1, "PI": 0}
    rows = [
        row("XKF4", 10, C=0, PI=0, SS=using),
        row("PARM", 20, Name=name, Value=value),
        row("GPS", 21, I=0, Status=1, Lat=1.0, Lng=2.0),
        row("XKF4", 23, SS=0, **core_1),  # not the core in charge
        row("XKF4", 24, C=0, PI=0, SS=0),
        row("XKF4", 25, C=0, PI=0, SS=0),
        row("PARM", 50, Name=name, Value=NORMAL[name]),
        row("GPS", 51, I=0, Status=3, Lat=1.0, Lng=2.0),
        row("XKF4", 52, C=0, PI=0, SS=using),
    ]
    recording = to_recording([*FLIGHT, *rows])
    assert recording.faults == (FaultInterval("gps-loss", 20, 50),)
    assert [p.t_s for p in recording.raw_gps] == [0, 51]
    assert recording.gps_in_use == (Flag(10, True), Flag(24, False), Flag(52, True))
