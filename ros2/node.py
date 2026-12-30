"""Publish a flight as ROS 2 topics while it is flown, and record it to a bag (SYS-ROS-001).

Run: ``pixi run -e ros ros-node``, then in another terminal ``pixi run fly --live``.

It only listens. The bag goes to ``runs/<run>/<flight>/bag``. Times are simulation
times, on /clock too. Positions in ``home`` are metres east, north and up from
where the flight began.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
from pathlib import Path
from typing import Any

import rclpy
import rosbag2_py
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

from core.geometry import Plane
from ros2.convert import east_north, is_name, orientation
from runner.live import HOST, PORT

ROOT = Path(__file__).resolve().parent.parent
FAST = QoSProfile(depth=50)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # for late viewers
TOPICS = {
    "/clock": (Clock, "rosgraph_msgs/msg/Clock", FAST),
    "/truth/pose": (PoseStamped, "geometry_msgs/msg/PoseStamped", FAST),
    "/truth/fix": (NavSatFix, "sensor_msgs/msg/NavSatFix", FAST),
    "/autopilot/pose": (PoseStamped, "geometry_msgs/msg/PoseStamped", FAST),
    "/autopilot/fix": (NavSatFix, "sensor_msgs/msg/NavSatFix", FAST),
    "/autopilot/raw_gps": (NavSatFix, "sensor_msgs/msg/NavSatFix", FAST),
    "/autopilot/mode": (String, "std_msgs/msg/String", LATCHED),
    "/fault": (String, "std_msgs/msg/String", LATCHED),
    "/flight": (String, "std_msgs/msg/String", LATCHED),
    "/verdict": (String, "std_msgs/msg/String", LATCHED),
}


class Republisher:
    def __init__(self, node: Any) -> None:
        self._node = node
        self._publishers = {
            name: node.create_publisher(kind, name, qos) for name, (kind, _, qos) in TOPICS.items()
        }
        self._bag: Any = None
        self._home: Plane | None = None
        self._said: dict[str, str] = {}
        self._t_s = 0.0
        self._next = 0
        self._lost = 0

    def handle(self, message: dict[str, Any]) -> bool:
        """Returns whether this ended a flight."""
        if message["kind"] == "flight":
            self._begin(message)
        elif self._next == 0:
            return False  # joined halfway: wait for the next flight
        self._lost += message["n"] - self._next
        self._next = message["n"] + 1
        if message["kind"] == "sample":
            self._sample(message)
        elif message["kind"] == "verdict":
            text = f"{message['verdict']} {message['reason']}".strip()
            self._say("/verdict", text)
            self._node.get_logger().info(f"{text}, {self._lost} messages lost")
            self.close()
            return True
        return False

    def close(self) -> None:
        if self._bag is not None:
            self._bag.close()
        self._bag = None
        self._next = 0

    def _begin(self, message: dict[str, Any]) -> None:
        self.close()
        self._home, self._said, self._t_s, self._lost = None, {}, 0.0, 0
        self._next = message["n"]
        run, flight = message["run"], message["flight"]
        folder = ROOT / "runs" / run / flight
        if is_name(run) and is_name(flight) and folder.is_dir():
            self._bag = _open_bag(folder / "bag")
        else:
            self._node.get_logger().warning("no such flight folder: not recording")
        self._node.get_logger().info(f"watching {flight}")
        for name, text in (("/flight", flight), ("/verdict", ""), ("/fault", "")):
            self._say(name, text)

    def _sample(self, m: dict[str, Any]) -> None:
        self._t_s = m["t_s"]
        truth, estimate = m["truth"], m["estimate"]
        if self._home is None:
            self._home = Plane(truth["lat_deg"], truth["lon_deg"])
        self._send("/clock", Clock(clock=self._stamp()))
        for name, there in (("/truth", truth), ("/autopilot", estimate)):
            self._send(f"{name}/pose", self._pose(self._home, there))
            self._send(f"{name}/fix", self._fix(there))
        self._send("/autopilot/raw_gps", self._fix(m["raw_gps"]))
        self._say("/autopilot/mode", m["mode"])
        self._say("/fault", m["fault"])

    def _pose(self, home: Plane, there: dict[str, float]) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = self._stamp(), "home"
        p, q = pose.pose.position, pose.pose.orientation
        p.x, p.y = east_north(home, there["lat_deg"], there["lon_deg"])
        p.z = there["height_m"]
        q.x, q.y, q.z, q.w = orientation(there["roll_deg"], there["pitch_deg"], there["yaw_deg"])
        return pose

    def _fix(self, there: dict[str, float] | None) -> NavSatFix:
        """Without altitude: ROS wants it above the ellipsoid, ours is above home."""
        fix = NavSatFix()
        fix.header.stamp, fix.header.frame_id = self._stamp(), "gps"
        fix.status.status = NavSatStatus.STATUS_NO_FIX if there is None else NavSatStatus.STATUS_FIX
        fix.latitude = math.nan if there is None else there["lat_deg"]
        fix.longitude = math.nan if there is None else there["lon_deg"]
        fix.altitude = math.nan
        return fix

    def _stamp(self) -> Time:
        ms = round(self._t_s * 1000)
        return Time(sec=ms // 1000, nanosec=ms % 1000 * 1_000_000)

    def _say(self, name: str, text: str) -> None:
        """Only when it changes."""
        if self._said.get(name) != text:
            self._said[name] = text
            self._send(name, String(data=text))

    def _send(self, name: str, message: Any) -> None:
        self._publishers[name].publish(message)
        if self._bag is not None:
            self._bag.write(name, serialize_message(message), round(self._t_s * 1000) * 1_000_000)


def _open_bag(path: Path) -> Any:
    bag = rosbag2_py.SequentialWriter()
    bag.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    for i, (name, (_, kind, qos)) in enumerate(TOPICS.items()):
        offered = rosbag2_py._storage.QoS(qos.depth).reliable()
        if qos is LATCHED:
            offered = offered.transient_local()
        bag.create_topic(rosbag2_py.TopicMetadata(i, name, kind, "cdr", [offered]))
    return bag


def main() -> None:
    parser = argparse.ArgumentParser(description="Show and record flights in ROS 2.")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--flights", type=int, default=0, help="stop after so many (0: never)")
    args = parser.parse_args()
    listener = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    listener.bind((HOST, args.port))
    listener.settimeout(0.2)
    rclpy.init()
    node = rclpy.create_node("autopilot_fit")
    republisher = Republisher(node)
    node.get_logger().info(f"waiting for flights on port {args.port}")
    seen = 0
    try:
        while rclpy.ok() and (args.flights == 0 or seen < args.flights):
            try:
                data = listener.recv(65535)
            except TimeoutError:
                continue
            seen += republisher.handle(json.loads(data))
    except KeyboardInterrupt:
        pass
    finally:
        republisher.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
