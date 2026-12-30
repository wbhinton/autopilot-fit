"""Send a copy of a flight to the ROS 2 node, one way (D-004, SYS-ROS-002).

UDP on this machine, never waiting: with nobody listening, or a listener that is
stuck, the flight goes on the same. Each datagram is one JSON object:

    {"n": 0, "kind": "flight", "run": "20261230-120000", "flight": "TC-000"}
    {"n": 1, "kind": "sample", ...the fields of core.autopilot.Live}
    {"n": 2, "kind": "verdict", "verdict": "PASS", "reason": ""}
"""

from __future__ import annotations

import contextlib
import json
import socket
from dataclasses import asdict
from typing import Any

from core.autopilot import Live
from core.grade import Grade

HOST, PORT = "127.0.0.1", 14600


class Sender:
    def __init__(self, port: int = PORT) -> None:
        self._to = (HOST, port)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setblocking(False)
        self._n = 0

    def flight(self, run: str, flight: str) -> None:
        self._send("flight", run=run, flight=flight)

    def sample(self, live: Live) -> None:
        self._send("sample", **asdict(live))

    def verdict(self, grade: Grade) -> None:
        self._send("verdict", verdict=str(grade.verdict), reason=grade.reason)

    def _send(self, kind: str, **fields: Any) -> None:
        data = json.dumps({"n": self._n, "kind": kind, **fields}).encode()
        self._n += 1  # counts lost ones too, so that the node can tell
        with contextlib.suppress(OSError):
            self._socket.sendto(data, self._to)
