"""The link to ArduPlane: TCP, its mode numbers, and missions."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

from pymavlink import mavutil

from adapters.ardupilot.mission import FRAME, Item
from adapters.ardupilot.modes import mode_name
from adapters.link import RETRY_S, Connection, mavlink
from adapters.link import Link as MavlinkLink
from core.autopilot import RigError


def connect(port: int) -> Connection:
    try:
        connection: Connection = mavutil.mavlink_connection(
            f"tcp:127.0.0.1:{port}", source_system=255, retries=50, reconnect_delay=0.1
        )
    except OSError as error:
        raise RigError(f"no simulator on port {port}: {error}") from error
    return connection


class Link(MavlinkLink):
    autopilot = mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
    mode_name = staticmethod(mode_name)

    def upload_mission(self, items: Sequence[Item], timeout_s: float = 20.0) -> None:
        """The autopilot asks for the items one by one, and acknowledges the lot."""
        to = (self._connection.target_system, self._connection.target_component)
        mav = self._connection.mav
        end = self.now_s + timeout_s
        active = -math.inf
        while self.now_s <= end:
            if self.now_s >= active + RETRY_S:
                mav.mission_count_send(*to, len(items))
                active = self.now_s
            message = self.receive()
            kind = "" if message is None else message.get_type()
            if kind in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
                active = self.now_s
                item = items[message.seq]
                command = mavlink.MAV_CMD_NAV_WAYPOINT
                mav.mission_item_int_send(*to, message.seq, FRAME, command, 0, 1, 0, 0, 0, 0, *item)
            elif kind == "MISSION_ACK":
                if message.type != mavlink.MAV_MISSION_ACCEPTED:
                    raise RigError(f"mission refused, MAV_MISSION_RESULT {message.type}")
                return
        raise RigError(f"mission not uploaded within {timeout_s:.0f} s")

    def download_mission(self) -> list[Any]:
        to = (self._connection.target_system, self._connection.target_component)
        mav = self._connection.mav
        count = self._repeat(
            lambda: mav.mission_request_list_send(*to),
            lambda m: m.get_type() == "MISSION_COUNT",
            "request for the mission",
            10.0,
        ).count
        return [self._download_item(seq) for seq in range(count)]

    def _download_item(self, seq: int) -> Any:
        return self._repeat(
            lambda: self._connection.mav.mission_request_int_send(
                self._connection.target_system, self._connection.target_component, seq
            ),
            lambda m: m.get_type() == "MISSION_ITEM_INT" and m.seq == seq,
            f"request for mission item {seq}",
            10.0,
        )
