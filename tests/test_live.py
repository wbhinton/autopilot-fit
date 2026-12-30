"""The copy for ROS 2 cannot disturb a flight, and says the right thing (SYS-ROS-001, -002)."""

import json
import math
import socket
from dataclasses import asdict
from types import SimpleNamespace
from typing import Any

import pytest

from adapters.ardupilot.autopilot import live_truth
from adapters.watch import Watcher
from core.autopilot import Live, Mode, Position, State, Truth
from core.geometry import Plane
from core.grade import Grade, Verdict
from ros2.convert import Quaternion, east_north, is_name, orientation
from runner.live import HOST, Sender

STATE = State(12.0, Mode.LOITER, True, 99, -35.0, 149.0)
HERE = Truth(12.0, -35.0, 149.0, 99, 30, 2, 90)
LIVE = Live(12.0, "loiter", HERE, HERE, None, "gps-loss")


def message(kind: str, **fields: float) -> Any:
    return SimpleNamespace(get_type=lambda: kind, **fields)


SIM = message(
    "SIM_STATE", lat_int=-350000000, lon_int=1490000000, alt=684, roll=0.5, pitch=0, yaw=-0.1
)
ATTITUDE = message("ATTITUDE", roll=0.4, pitch=0, yaw=0)


def test_what_is_sent_is_the_flight() -> None:
    seen: list[Live] = []
    watcher = Watcher(seen.append, live_truth)
    watcher.see(ATTITUDE, STATE)
    assert not seen  # no truth yet
    watcher.see(SIM, STATE)
    watcher.see(message("GPS_RAW_INT", fix_type=6, lat=-350010000, lon=1490000000), STATE)
    watcher.fault = "gps-jump"
    watcher.see(ATTITUDE, STATE)
    watcher.see(message("GPS_RAW_INT", fix_type=1, lat=0, lon=0), STATE)
    watcher.see(ATTITUDE, STATE)
    first, second = seen
    assert first.truth.height_m == pytest.approx(100)
    assert first.truth.roll_deg == pytest.approx(28.6, abs=0.1)
    assert first.truth.yaw_deg == pytest.approx(354.3, abs=0.1)
    assert first.estimate.height_m == 99
    assert first.raw_gps == Position(12.0, -35.001, 149.0)
    assert (first.mode, first.fault) == ("loiter", "gps-jump")
    assert second.raw_gps is None


def test_a_broken_watcher_is_dropped() -> None:
    calls = []

    def broken(live: Live) -> None:
        calls.append(live)
        raise RuntimeError("no")

    watcher = Watcher(broken, live_truth)
    for m in (SIM, ATTITUDE, ATTITUDE):
        watcher.see(m, STATE)
    assert len(calls) == 1


def test_sender_numbers_its_messages() -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener:
        listener.bind((HOST, 0))
        listener.settimeout(2)
        sender = Sender(listener.getsockname()[1])
        sender.flight("run", "TC-000")
        sender.sample(LIVE)
        sender.verdict(Grade(Verdict.FAIL, "why"))
        got = [json.loads(listener.recv(65535)) for _ in range(3)]
    assert [(m["n"], m["kind"]) for m in got] == [(0, "flight"), (1, "sample"), (2, "verdict")]
    assert got[1]["truth"] == asdict(HERE)
    assert got[2]["verdict"] == "FAIL"


def test_nobody_or_a_stuck_listener_does_not_matter() -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as stuck:
        stuck.bind((HOST, 0))
        port = stuck.getsockname()[1]
        sender = Sender(port)
        for _ in range(5000):
            sender.sample(LIVE)
    for _ in range(10):
        sender.sample(LIVE)


def rotate(q: Quaternion, v: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z, w = q
    a, b, c = v
    tx, ty, tz = 2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)
    return (
        a + w * tx + y * tz - z * ty,
        b + w * ty + z * tx - x * tz,
        c + w * tz + x * ty - y * tx,
    )


@pytest.mark.parametrize(
    ("angles", "nose", "left_wing"),
    [
        ((0, 0, 90), (1, 0, 0), (0, 1, 0)),  # east; left is north
        ((0, 0, 0), (0, 1, 0), (-1, 0, 0)),  # north; left is west
        ((0, 90, 0), (0, 0, 1), (-1, 0, 0)),  # nose up
        ((90, 0, 90), (1, 0, 0), (0, 0, 1)),  # right bank: left wing up
        ((90, 0, 180), (0, -1, 0), (0, 0, 1)),
    ],
)
def test_attitude_in_ros_axes(
    angles: tuple[float, float, float],
    nose: tuple[float, float, float],
    left_wing: tuple[float, float, float],
) -> None:
    q = orientation(*angles)
    assert math.hypot(*q) == pytest.approx(1)
    assert rotate(q, (1, 0, 0)) == pytest.approx(nose, abs=1e-9)
    assert rotate(q, (0, 1, 0)) == pytest.approx(left_wing, abs=1e-9)


def test_east_is_x() -> None:
    x, y = east_north(Plane(-35, 149), -35, 149.001)
    assert x == pytest.approx(91.2, abs=0.2)
    assert y == pytest.approx(0)


@pytest.mark.parametrize("name", ["", "..", "a/b", "/tmp", "a b", ".x"])
def test_folder_names_from_the_network_are_checked(name: str) -> None:
    assert not is_name(name)
    assert is_name("TC-202a-090-r1")
