"""The link to PX4: UDP to its ground station port, and its mode numbers."""

from __future__ import annotations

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
