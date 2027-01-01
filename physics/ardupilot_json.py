"""Fly the JSBSim aircraft for ArduPilot's SITL (D-031).

ArduPilot, started with ``--model JSON:127.0.0.1``, sends its servo outputs over UDP and waits
for the motion that follows from them, so both sides run in step at any speed. The format is in
ArduPilot's ``libraries/SITL/examples/JSON/readme.md``, read at 4.7.3. ArduPilot still makes the
sensor data, and with it the GPS faults.

Run: ``python -m physics.ardupilot_json --port 9002 --home LAT,LON,ALT,HEADING``
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
from collections.abc import Sequence

from physics.aircraft import Aircraft, Controls, Motion, PhysicsError

PORT = 9002  # and 10 more for each instance
HOST = "127.0.0.1"
SERVOS = struct.Struct("<HHI16H")
MAGIC = 18458
SILENT_S = 30.0  # then ArduPilot is gone, and so are we
LEFT, RIGHT, MOTOR = 0, 1, 2  # SERVO1 to SERVO3 in fpv31.parm


def parse_servos(packet: bytes) -> tuple[int, Sequence[int]]:
    """Frame number and pulse widths, us."""
    if len(packet) != SERVOS.size:
        raise ValueError(f"{len(packet)} bytes, not {SERVOS.size}")
    magic, _rate, frame, *pwm = SERVOS.unpack(packet)
    if magic != MAGIC:
        raise ValueError(f"magic {magic}, not {MAGIC}")
    return frame, pwm


def to_controls(pwm: Sequence[int]) -> Controls:
    """ArduPlane's elevon mixer moves both servos up for nose up. No pulses (0): neutral."""

    def surface(us: int) -> float:
        return (us - 1500) / 500 if us else 0.0

    motor = (pwm[MOTOR] - 1000) / 1000 if pwm[MOTOR] else 0.0
    return Controls(surface(pwm[LEFT]), surface(pwm[RIGHT]), max(motor, 0.0))


def to_message(motion: Motion) -> bytes:
    """Written by hand: ArduPilot's parser does not know exponents, which ``json`` uses."""

    def row(values: Sequence[float]) -> str:
        return "[" + ",".join(f"{v:.7f}" for v in values) + "]"

    return (
        f'\n{{"timestamp":{motion.t_s:.6f}'
        f',"imu":{{"gyro":{row(motion.rates_rad_s)},"accel_body":{row(motion.accel_ms2)}}}'
        f',"position":{row(motion.position_m)},"attitude":{row(motion.attitude_rad)}'
        f',"velocity":{row(motion.velocity_ms)},"airspeed":{motion.airspeed_ms:.7f}}}\n'
    ).encode()


def serve(aircraft: Aircraft, sock: socket.socket) -> None:
    """Answer until ArduPilot falls silent."""
    sock.settimeout(SILENT_S)
    last, answer = -1, b""
    while True:
        try:
            packet, sender = sock.recvfrom(256)
        except TimeoutError:
            return
        except ConnectionResetError:  # Windows: the last answer found nobody
            continue
        frame, pwm = parse_servos(packet)
        if frame != last:  # the same frame again: our answer was lost
            answer = to_message(aircraft.step(to_controls(pwm)))
            last = frame
        sock.sendto(answer, sender)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="JSBSim flight model for ArduPilot's SITL.")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--home", required=True, help="LAT,LON,ALT,HEADING as for ArduPilot")
    args = parser.parse_args(argv)
    lat, lon, alt, heading = map(float, args.home.split(","))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((HOST, args.port))
        try:
            serve(Aircraft(lat, lon, alt, heading), sock)
        except (PhysicsError, ValueError) as error:
            print(f"physics: {error}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
