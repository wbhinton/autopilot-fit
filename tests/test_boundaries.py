"""SYS-LNK-003: the core knows neither MAVLink, ROS nor any adapter."""

import ast
from pathlib import Path

CORE = Path(__file__).resolve().parent.parent / "core"
FORBIDDEN = {"adapters", "mavsdk", "pymavlink", "rclpy", "ros2"}


def test_core_imports_no_autopilot_or_ros_code() -> None:
    files = list(CORE.rglob("*.py"))
    assert files
    for path in files:
        for node in ast.walk(ast.parse(path.read_text())):
            names: list[str] = []
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""]
            for name in names:
                assert name.split(".")[0] not in FORBIDDEN, f"{path.name} imports {name}"
