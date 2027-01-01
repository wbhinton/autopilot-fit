"""The JSBSim aircraft and its answers to ArduPilot, without ArduPilot (SYS-FDM-001, -002)."""

import json
import math
import socket
import threading

import pytest

from aircraft.fpv31 import make_model
from physics import ardupilot_json
from physics.aircraft import RATE_HZ, Aircraft, Controls, Motion
from physics.ardupilot_json import MAGIC, SERVOS, parse_servos, serve, to_controls, to_message

HOME = (-35.363261, 149.165230, 584.0, 353.0)
NEUTRAL = [1500, 1500, 1000] + [1500] * 13


def packet(frame: int, pwm: list[int] = NEUTRAL) -> bytes:
    return SERVOS.pack(MAGIC, RATE_HZ, frame, *pwm)


def climb(seconds: float = 4.0) -> tuple[Aircraft, Motion]:
    aircraft = Aircraft(*HOME)
    motion = aircraft.motion()
    for _ in range(round(seconds * RATE_HZ)):
        up = 1.5 * (0.2 - motion.attitude_rad[1]) - 0.1 * motion.rates_rad_s[1]
        motion = aircraft.step(Controls(up, up, 1.0))
    return aircraft, motion


def test_model_file_is_what_the_generator_writes() -> None:
    assert make_model.MODEL.read_text(encoding="utf-8") == make_model.model_xml()


def test_model_trims_where_avl_does() -> None:
    """AVL at 719 g and 16 m/s: alpha 4.2 deg, elevons 1.6 deg up."""
    alpha, elevons = math.radians(4.2), math.radians(1.6)
    lift = make_model.CL_ALPHA * alpha + make_model.CL_ELEVATOR * elevons
    weight = 0.719 * 9.81 / (0.5 * 1.225 * 16**2 * make_model.AREA_M2)
    assert lift == pytest.approx(weight, rel=0.03)
    moment = make_model.CM_ALPHA * alpha + make_model.CM_ELEVATOR * elevons
    assert moment == pytest.approx(0, abs=0.001)


def test_model_has_the_measured_top_speed() -> None:
    def surplus(speed: float) -> float:
        drag = 0.5 * 1.225 * speed**2 * make_model.AREA_M2 * make_model.level_cd(speed)
        return make_model.thrust_n(speed, 1.0) - drag

    assert surplus(26.3) > 0 > surplus(27.3)


def test_at_rest_it_feels_one_g_upwards() -> None:
    motion = Aircraft(*HOME).motion()
    assert motion.accel_ms2[2] == pytest.approx(-9.8, abs=0.05)
    assert math.hypot(*motion.velocity_ms) < 0.01
    assert math.degrees(motion.attitude_rad[2]) == pytest.approx(353, abs=0.1)
    assert motion.position_m == pytest.approx((0, 0, 0), abs=0.001)


def test_it_takes_off_along_its_heading() -> None:
    _, motion = climb()
    north, east, down = motion.position_m
    assert down < -5
    assert math.degrees(math.atan2(east, north)) == pytest.approx(-7, abs=1)
    assert motion.airspeed_ms > 15


@pytest.mark.parametrize(("left", "right", "axis"), [(-0.3, 0.3, 0), (0.3, 0.3, 1)])
def test_surfaces_turn_it_the_right_way(left: float, right: float, axis: int) -> None:
    """Right elevon up rolls right, both up pitch up."""
    aircraft, before = climb()
    for _ in range(RATE_HZ // 5):
        after = aircraft.step(Controls(left, right, 1.0))
    assert after.rates_rad_s[axis] > before.rates_rad_s[axis] + 0.3


def test_same_commands_give_the_same_flight() -> None:
    assert climb()[1] == climb()[1]


def test_servo_packet() -> None:
    frame, pwm = parse_servos(packet(7, [2000, 1000, 1500] + [0] * 13))
    assert frame == 7
    assert to_controls(pwm) == Controls(1.0, -1.0, 0.5)
    assert to_controls([0] * 16) == Controls()
    with pytest.raises(ValueError, match="bytes"):
        parse_servos(b"short")
    with pytest.raises(ValueError, match="magic"):
        parse_servos(SERVOS.pack(1, 400, 0, *NEUTRAL))


def test_message_is_plain_json_without_exponents() -> None:
    tiny = (1e-9, -2e-8, 1.0)
    text = to_message(Motion(1.5, tiny, tiny, tiny, tiny, tiny, 1e-12)).decode()
    assert text.startswith("\n") and text.endswith("\n")
    assert "e-" not in text
    fields = json.loads(text)
    assert fields["timestamp"] == 1.5
    assert set(fields) == {"timestamp", "imu", "position", "attitude", "velocity", "airspeed"}
    assert set(fields["imu"]) == {"gyro", "accel_body"}


def test_a_repeated_frame_does_not_advance_the_aircraft(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(ardupilot_json, "SILENT_S", 0.5)
    with (
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as ours,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as autopilot,
    ):
        ours.bind(("127.0.0.1", 0))
        autopilot.settimeout(5)
        thread = threading.Thread(target=serve, args=(Aircraft(*HOME), ours))
        thread.start()
        times = []
        for frame in (1, 2, 2, 3):
            autopilot.sendto(packet(frame), ours.getsockname())
            times.append(json.loads(autopilot.recv(2048))["timestamp"])
        thread.join(5)
        assert not thread.is_alive()  # silence ends it
    assert times == pytest.approx([1 / RATE_HZ, 2 / RATE_HZ, 2 / RATE_HZ, 3 / RATE_HZ])
