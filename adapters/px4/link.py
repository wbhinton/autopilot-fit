"""The link to PX4: UDP to its ground station port, and its mode numbers."""

from __future__ import annotations

import struct

from pymavlink import mavutil

from adapters.link import Connection, mavlink
from adapters.link import Link as MavlinkLink
from adapters.px4.modes import mode_name


def connect(port: int) -> Connection:
    """PX4 answers whoever speaks to this port first."""
    connection: Connection = mavutil.mavlink_connection(
        f"udpout:127.0.0.1:{port}", source_system=255
    )
    return connection


class Link(MavlinkLink):
    autopilot = mavlink.MAV_AUTOPILOT_PX4
    mode_name = staticmethod(mode_name)

    def mode_parameters(self, mode: int) -> tuple[int, ...]:
        return mode >> 16 & 0xFF, mode >> 24

    def set_integer(self, name: str, value: int) -> None:
        """PX4 sends the bytes of an integer in the message's float field."""
        self.set_parameter(name, as_float_bits(value), kind=mavlink.MAV_PARAM_TYPE_INT32)


def as_float_bits(value: int) -> float:
    bits: float = struct.unpack("<f", struct.pack("<i", value))[0]
    return bits
