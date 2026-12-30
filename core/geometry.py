"""Flat-earth geometry, good for the few hundred metres of a loiter."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import NamedTuple

METRES_PER_DEG = 111319.49  # of latitude, on a sphere


class Point(NamedTuple):
    north_m: float
    east_m: float


class Circle(NamedTuple):
    centre: Point
    radius_m: float

    def distance(self, p: Point) -> float:
        """How far ``p`` is from the circle line, inside or outside."""
        return abs(math.dist(self.centre, p) - self.radius_m)

    def bearing_deg(self, p: Point) -> float:
        north, east = p.north_m - self.centre.north_m, p.east_m - self.centre.east_m
        return math.degrees(math.atan2(east, north)) % 360


class Plane(NamedTuple):
    """A local plane that touches the earth at this point."""

    lat_deg: float
    lon_deg: float

    def point(self, lat_deg: float, lon_deg: float) -> Point:
        east_scale = METRES_PER_DEG * math.cos(math.radians(self.lat_deg))
        return Point(
            (lat_deg - self.lat_deg) * METRES_PER_DEG, (lon_deg - self.lon_deg) * east_scale
        )

    def position(self, north_m: float, east_m: float) -> tuple[float, float]:
        """Latitude and longitude: the inverse of ``point``."""
        east_scale = METRES_PER_DEG * math.cos(math.radians(self.lat_deg))
        return self.lat_deg + north_m / METRES_PER_DEG, self.lon_deg + east_m / east_scale


def fit_circle(points: Sequence[Point]) -> Circle | None:
    """Least-squares circle, or None when the points lie on a line or are too few."""
    n = len(points)
    if n < 3:
        return None
    mean = Point(sum(p.north_m for p in points) / n, sum(p.east_m for p in points) / n)
    x = [p.north_m - mean.north_m for p in points]
    y = [p.east_m - mean.east_m for p in points]
    z = [a * a + b * b for a, b in zip(x, y, strict=True)]
    xx, yy = sum(a * a for a in x), sum(b * b for b in y)
    xy = sum(a * b for a, b in zip(x, y, strict=True))
    xz = sum(a * c for a, c in zip(x, z, strict=True)) / 2
    yz = sum(b * c for b, c in zip(y, z, strict=True)) / 2
    determinant = xx * yy - xy * xy
    if determinant <= 1e-9 * (xx + yy) ** 2:
        return None
    u, v = (xz * yy - yz * xy) / determinant, (yz * xx - xz * xy) / determinant
    centre = Point(mean.north_m + u, mean.east_m + v)
    return Circle(centre, math.sqrt(u * u + v * v + (xx + yy) / n))
