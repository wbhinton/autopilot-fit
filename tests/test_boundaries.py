"""SYS-LNK-003: the core knows neither MAVLink, ROS nor any adapter."""

import ast
from pathlib import Path

import pytest

CORE = Path(__file__).resolve().parent.parent / "core"
ROS = {"rclpy", "ros2", "rosbag2_py"}
FORBIDDEN = {"adapters", "jsbsim", "physics", "mavsdk", "pymavlink", *ROS}


def test_core_imports_no_autopilot_or_ros_code() -> None:
    _check(CORE, FORBIDDEN)


@pytest.mark.parametrize("folder", ["adapters", "runner"])
def test_nothing_that_flies_or_grades_imports_ros(folder: str) -> None:
    """SYS-ROS-002: it must work without ROS installed."""
    _check(CORE.parent / folder, ROS)


def _check(folder: Path, forbidden: set[str]) -> None:
    files = list(folder.rglob("*.py"))
    assert files
    for path in files:
        for node in ast.walk(ast.parse(path.read_text())):
            names: list[str] = []
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""]
            for name in names:
                assert name.split(".")[0] not in forbidden, f"{path.name} imports {name}"
