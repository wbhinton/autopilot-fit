"""The MAVLink link to ArduPlane: simulation time, commands and parameters.

Everything waits by reading messages. Waits end on simulation time; the host
clock only finds a silent link (SYS-LNK-002, D-014).
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from typing import Any, Protocol

from pymavlink import mavutil

from adapters.ardupilot.mission import FRAME, Item
from adapters.ardupilot.modes import mode_name
from core.autopilot import LinkSilentError, RigError, State

SILENT_S = 2.0  # host clock (guess, SYS-LNK-002)
HEARTBEAT_S = 0.5  # host clock
RETRY_S = 1.0  # simulation time between tries of a command
READ_S = 0.1  # host clock, longest single wait for a message
# ATTITUDE is our clock. ArduPlane refuses rates near its 50 Hz main loop.
RATES_HZ = {"ATTITUDE": 25, "GLOBAL_POSITION_INT": 10, "SYS_STATUS": 2}

mavlink = mavutil.mavlink


class Connection(Protocol):
    """The part of ``mavutil.mavfile`` used here, so that tests can replace it."""

    mav: Any
    target_system: int
    target_component: int

    def recv_match(self, *, blocking: bool, timeout: float) -> Any: ...

    def close(self) -> None: ...


def connect(port: int) -> Connection:
    try:
        connection: Connection = mavutil.mavlink_connection(
            f"tcp:127.0.0.1:{port}", source_system=255, retries=50, reconnect_delay=0.1
        )
    except OSError as error:
        raise RigError(f"no simulator on port {port}: {error}") from error
    return connection


class Link:
    def __init__(
        self,
        connection: Connection,
        running: Callable[[], bool] = lambda: True,
        host_clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._connection = connection
        self._running = running
        self._host_clock = host_clock
        self._heard = host_clock()
        self.longest_gap_s = 0.0  # since the link was opened
        self._heartbeat_sent = -HEARTBEAT_S + self._heard
        self.now_s = 0.0
        self._mode = -1
        self._armed = False
        self.ready_to_arm = False
        self.on_message: Callable[[Any, State], None] | None = None
        self._height_m = 0.0
        self._lat_deg = self._lon_deg = 0.0

    def open(self, timeout_s: float = 30.0) -> None:
        """Wait for the autopilot, then ask for the messages we live on."""
        self.wait_for(lambda: self._mode >= 0, "a heartbeat", timeout_s)
        self.ask_for(RATES_HZ)
        self.wait_for(lambda: self.now_s > 0, "simulation time", timeout_s)
        self.longest_gap_s = 0.0

    def ask_for(self, rates_hz: dict[str, int]) -> None:
        for name, hz in rates_hz.items():
            message = getattr(mavlink, f"MAVLINK_MSG_ID_{name}")
            self.command(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, message, 1e6 / hz)

    def close(self) -> None:
        self._connection.close()

    def state(self) -> State:
        return State(
            self.now_s,
            mode_name(self._mode),
            self._armed,
            self._height_m,
            self._lat_deg,
            self._lon_deg,
        )

    def receive(self) -> Any:
        """Handle one message, or raise when the link is silent."""
        if not self._running():
            raise RigError("the simulator has stopped")
        if self._host_clock() - self._heartbeat_sent >= HEARTBEAT_S:
            self._heartbeat_sent = self._host_clock()
            self._connection.mav.heartbeat_send(
                mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
            )
        message = self._connection.recv_match(blocking=True, timeout=READ_S)
        if message is None:
            silent = self._host_clock() - self._heard
            if silent >= SILENT_S:
                raise LinkSilentError(f"link silent for {silent:.1f} s at t = {self.now_s:.2f} s")
            return None
        heard = self._host_clock()
        self.longest_gap_s = max(self.longest_gap_s, heard - self._heard)
        self._heard = heard
        match message.get_type():
            case "ATTITUDE":
                self.now_s = message.time_boot_ms / 1000
            case "GLOBAL_POSITION_INT":
                self._height_m = message.relative_alt / 1000
                self._lat_deg, self._lon_deg = message.lat / 1e7, message.lon / 1e7
            case "SYS_STATUS":
                ready = message.onboard_control_sensors_health & mavlink.MAV_SYS_STATUS_PREARM_CHECK
                self.ready_to_arm = bool(ready)
            case "HEARTBEAT" if message.autopilot == mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                self._mode = message.custom_mode
                self._armed = bool(message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if self.on_message is not None:
            self.on_message(message, self.state())
        return message

    def wait_for(self, done: Callable[[], bool], what: str, timeout_s: float) -> None:
        end = self.now_s + timeout_s
        while not done():
            if self.now_s > end:
                raise RigError(f"no {what} within {timeout_s:.0f} s")
            self.receive()

    def wait_until(self, t_s: float) -> None:
        while self.now_s < t_s:
            self.receive()

    def command(self, command: int, *parameters: float, timeout_s: float = 10.0) -> None:
        """Send a command, again if need be, until the autopilot accepts it."""
        filled = [*parameters, *[0.0] * (7 - len(parameters))]
        self._repeat(
            lambda: self._connection.mav.command_long_send(
                self._connection.target_system,
                self._connection.target_component,
                command,
                0,
                *filled,
            ),
            lambda m: (
                m.get_type() == "COMMAND_ACK"
                and m.command == command
                and m.result == mavlink.MAV_RESULT_ACCEPTED
            ),
            f"command {command}",
            timeout_s,
        )

    def set_mode(self, mode: int) -> None:
        """Change mode. "Accepted" is not enough: wait until the autopilot reports the mode."""
        flag = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        self.command(mavlink.MAV_CMD_DO_SET_MODE, flag, mode)
        self.wait_for(lambda: self._mode == mode, f"change to mode {mode}", 5.0)

    def set_parameter(self, name: str, value: float, timeout_s: float = 10.0) -> None:
        """Set a parameter and wait until the autopilot repeats the value."""
        self._repeat(
            lambda: self._connection.mav.param_set_send(
                self._connection.target_system,
                self._connection.target_component,
                name.encode(),
                value,
                mavlink.MAV_PARAM_TYPE_REAL32,
            ),
            lambda m: (
                m.get_type() == "PARAM_VALUE"
                and m.param_id == name
                and abs(m.param_value - value) <= 1e-6 * abs(value)
            ),
            f"parameter {name} = {value}",
            timeout_s,
        )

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

    def _repeat(
        self, send: Callable[[], None], answers: Callable[[Any], bool], what: str, timeout_s: float
    ) -> Any:
        """Send until a message answers, and return that message."""
        start = self.now_s
        while self.now_s <= start + timeout_s:
            send()
            sent = self.now_s
            while self.now_s < sent + RETRY_S:
                message = self.receive()
                if message is not None and answers(message):
                    return message
        raise RigError(f"{what} was not accepted within {timeout_s:.0f} s")
