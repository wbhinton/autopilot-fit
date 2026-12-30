"""Did the wind blow as asked? Measured from truth, not taken from a setting.

Over the ground an aircraft moves with its own airspeed plus the wind. So the mean
wind is the distance covered, less the distance flown through the air. Sideslip is
left out; it is small and averages out.
"""

from __future__ import annotations

import bisect
import math
from itertools import pairwise

from core.autopilot import Recording, Wind
from core.geometry import Plane, Point

TOLERANCE_MS = 1.5  # vector difference of the means (guess)


def blowing_to(wind: Wind) -> Point:
    """The wind as a velocity, north and east."""
    to = math.radians(wind.from_deg + 180)
    return Point(wind.speed_ms * math.cos(to), wind.speed_ms * math.sin(to))


def mean_wind(recording: Recording, start: float, stop: float) -> Point | None:
    truth = [t for t in recording.truth if start <= t.t_s <= stop]
    speeds = recording.true_airspeed
    if len(truth) < 2 or not speeds:
        return None
    north = east = 0.0
    for a, b in pairwise(truth):
        i = min(bisect.bisect_left(speeds, a.t_s, key=lambda s: s.t_s), len(speeds) - 1)
        flown = speeds[i].ms * math.cos(math.radians(a.pitch_deg)) * (b.t_s - a.t_s)
        north += flown * math.cos(math.radians(a.yaw_deg))
        east += flown * math.sin(math.radians(a.yaw_deg))
    end = Plane(truth[0].lat_deg, truth[0].lon_deg).point(truth[-1].lat_deg, truth[-1].lon_deg)
    seconds = truth[-1].t_s - truth[0].t_s
    return Point((end.north_m - north) / seconds, (end.east_m - east) / seconds)


def wrong_wind(recording: Recording, wind: Wind, start: float, stop: float) -> str:
    """Why this was not the wind asked for, or an empty string."""
    measured = mean_wind(recording, start, stop)
    if measured is None:
        return "no truth to measure the wind from"
    if math.dist(measured, blowing_to(wind)) <= TOLERANCE_MS:
        return ""
    from_deg = math.degrees(math.atan2(-measured.east_m, -measured.north_m)) % 360
    return (
        f"the wind was {math.hypot(*measured):.1f} m/s from {from_deg:.0f} deg, "
        f"not {wind.speed_ms:.1f} from {wind.from_deg:.0f}"
    )
