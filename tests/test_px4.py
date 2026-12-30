"""The PX4 adapter without the simulator: modes, faults and the onboard log."""

import math
import struct
from types import SimpleNamespace
from typing import Any

import pytest

from adapters.px4.autopilot import live_truth
from adapters.px4.faults import EAST, FAULT_NAMES, NORMAL, NORTH, SATELLITES, fault_parameter
from adapters.px4.link import Link, as_float_bits
from adapters.px4.modes import NAV_STATES, SUB_MODES, custom_mode, mode_name, nav_state_name
from adapters.px4.onboard_log import (
    ATTITUDE,
    CONFIGURED,
    ESTIMATE,
    ESTIMATOR,
    POSITION,
    RAW_GPS,
    STATUS,
    VELOCITY,
    to_recording,
)
from adapters.px4.sitl import own_parameters
from core.autopilot import FaultInterval, Flag, GpsJump, GpsLoss, Mode, RcLoss, RcSignal, RigError

PARAMETERS = {
    **dict(zip(CONFIGURED, (45.0, 7.0, 6.0, 5.0), strict=True)),
    **NORMAL,
    "SIH_WIND_N": 0.0,
    "SIH_WIND_E": 0.0,
}
INFO = {"ver_sw": "935addf1d6bec6e9", "ver_sw_release": 0x011200FF}
S = 1_000_000
Changes = list[tuple[int, str, float]]


def topics(seconds: int = 10) -> dict[str, dict[str, list[Any]]]:
    """North at 10 m/s, 30 deg of right bank, from 5 m up. Everything at 10 Hz, attitude at 100."""
    slow = [i * S // 10 for i in range(seconds * 10 + 1)]
    fast = [i * S // 100 for i in range(seconds * 100 + 1)]
    n = len(slow)
    lat = [47 + t / S * 1e-4 for t in slow]
    half = math.radians(15)
    return {
        POSITION: {
            "timestamp": slow,
            "lat": lat,
            "lon": [8.0] * n,
            "alt": [5.0 + t / S for t in slow],
        },
        ATTITUDE: {
            "timestamp": fast,
            "q[0]": [math.cos(half)] * len(fast),
            "q[1]": [math.sin(half)] * len(fast),
            "q[2]": [0.0] * len(fast),
            "q[3]": [0.0] * len(fast),
        },
        VELOCITY: {"timestamp": slow, "vx": [10.0] * n, "vy": [0.0] * n, "vz": [0.0] * n},
        RAW_GPS: {
            "timestamp": slow,
            "latitude_deg": lat,
            "longitude_deg": [8.0] * n,
            "fix_type": [3] * n,
        },
        ESTIMATE: {"timestamp": slow, "lat": lat, "lon": [8.0] * n},
        STATUS: {"timestamp": slow, "nav_state": [17] * 20 + [4] * 30 + [7] * (n - 50)},
        ESTIMATOR: {"timestamp": slow, "cs_gnss_pos": [0] * 10 + [1] * (n - 10)},
    }


def record(
    data: dict[str, dict[str, list[Any]]] | None = None, changes: Changes | None = None
) -> Any:
    return to_recording(
        data or topics(),
        INFO,
        PARAMETERS,
        changes or [],
        [(S, "[commander] \x1b[32mReady\x1b[0m\t")],
    )


def test_the_recording_is_the_flight() -> None:
    """SYS-GRD-002."""
    r = record()
    assert r.version == "PX4 v1.18.0 (935addf1d6)"
    assert (r.roll_limit_deg, r.min_airspeed_ms) == (45, 7)
    assert (r.rc_timeout_s, r.return_timeout_s) == (6, 5)
    assert [(m.t_s, m.text) for m in r.modes] == [(0, "takeoff"), (2, "loiter"), (5, "cruise")]
    assert r.gps_in_use == (Flag(0, False), Flag(1, True))
    assert r.messages[0].text == "[commander] Ready"
    middle = min(r.truth, key=lambda t: abs(t.t_s - 5.04))
    assert middle.t_s == pytest.approx(5.04)
    assert middle.lat_deg == pytest.approx(47 + 5.04e-4)  # filled in between two positions
    assert middle.height_m == pytest.approx(5.04)  # from the start, not from the sea
    assert (middle.roll_deg, middle.pitch_deg) == pytest.approx((30, 0))


@pytest.mark.parametrize(
    ("q", "angles"),
    [
        ((math.sqrt(0.5), 0, 0, math.sqrt(0.5)), (0, 0, 90)),
        ((math.sqrt(0.5), 0, 0, -math.sqrt(0.5)), (0, 0, 270)),
        ((math.cos(0.1), 0, math.sin(0.1), 0), (0, math.degrees(0.2), 0)),
        ((math.cos(0.1), -math.sin(0.1), 0, 0), (-math.degrees(0.2), 0, 0)),
    ],
)
def test_live_truth_angles(q: tuple[float, ...], angles: tuple[float, ...]) -> None:
    message = SimpleNamespace(
        get_type=lambda: "HIL_STATE_QUATERNION",
        attitude_quaternion=q,
        lat=473977430,
        lon=85455940,
        alt=90500,
    )
    truth = live_truth(message, 3.0)
    assert truth is not None
    assert (truth.lat_deg, truth.lon_deg, truth.height_m) == (47.397743, 8.545594, 90.5)
    assert (truth.roll_deg, truth.pitch_deg, truth.yaw_deg) == pytest.approx(angles)


def test_missing_truth_is_not_filled_in() -> None:
    """The grader must see the gap (SYS-GRD-001)."""
    data = topics()
    data[POSITION] = {k: v[:40] + v[60:] for k, v in data[POSITION].items()}
    times = [t.t_s for t in record(data).truth]
    assert not [t for t in times if 4.0 < t < 5.9]
    assert max(times) > 9


def test_a_lost_fix_is_not_a_position() -> None:
    data = topics()
    data[RAW_GPS]["fix_type"] = [3] * 40 + [0] * 61
    assert max(p.t_s for p in record(data).raw_gps) == pytest.approx(3.9)


def test_airspeed_is_against_the_wind_that_blew() -> None:
    """SIH_WIND_N is where the wind comes from: flying north into it adds up."""
    r = record(changes=[(5 * S, "SIH_WIND_N", 4.0)])
    speeds = {round(a.t_s, 1): a.ms for a in r.true_airspeed}
    assert (speeds[4.9], speeds[5.0]) == pytest.approx((10, 14))


def test_faults_from_the_logged_parameters() -> None:
    """SYS-FLT-001."""
    jump: Changes = [(2 * S, EAST, 50.0), (7 * S, EAST, 0.001)]
    assert record(changes=jump).faults == (FaultInterval("gps-jump", 2, 7),)
    assert record(changes=[(2 * S, NORTH, -50.0)]).faults == (FaultInterval("gps-jump", 2, None),)
    assert record(changes=[(2 * S, EAST, 0.001)]).faults == ()
    loss: Changes = [(3 * S, SATELLITES, 0), (8 * S, SATELLITES, 10)]
    assert record(changes=loss).faults == (FaultInterval("gps-loss", 3, 8),)


def test_a_log_without_what_is_graded_is_refused() -> None:
    data = topics()
    del data[ATTITUDE]
    with pytest.raises(RigError, match="attitude"):
        record(data)
    with pytest.raises(RigError, match="FW_R_LIM"):
        to_recording(topics(), INFO, {**NORMAL}, [], [])


def test_modes_are_the_same_live_and_in_the_log() -> None:
    assert set(SUB_MODES) == set(NAV_STATES.values()) == set(Mode)
    for number, mode in NAV_STATES.items():
        assert nav_state_name(number) == mode_name(custom_mode(mode)) == mode.value
    assert nav_state_name(2) == "PX4 state 2"
    assert mode_name(3 << 16) == "PX4 mode 3.0"


def test_a_mode_is_asked_for_as_main_and_sub_mode() -> None:
    parameters = Link.mode_parameters(None, custom_mode(Mode.LOITER))  # type: ignore[arg-type]
    assert parameters == (4, 3)


def test_jump_parameters_and_faults_we_cannot_make() -> None:
    assert fault_parameter(GpsJump(north_m=50)) == (NORTH, 50)
    assert fault_parameter(GpsJump(east_m=-50)) == (EAST, -50)
    for fault in (GpsJump(), GpsJump(50, 50)):
        with pytest.raises(ValueError):
            fault_parameter(fault)
    assert fault_parameter(GpsLoss()) == (SATELLITES, 0)
    with pytest.raises(RigError):
        fault_parameter(RcLoss(RcSignal.NO_PULSES))


def test_an_integer_travels_as_its_bytes() -> None:
    assert struct.pack("<f", as_float_bits(10)) == struct.pack("<i", 10)
    assert as_float_bits(0) == 0


def test_the_second_receiver_is_there_from_the_start() -> None:
    parameters = own_parameters()
    assert set(FAULT_NAMES) == {NORTH, EAST, SATELLITES} == set(NORMAL)
    assert float(parameters[EAST]) == NORMAL[EAST] != 0
    assert parameters["FW_R_LIM"] == "45"  # D-013
