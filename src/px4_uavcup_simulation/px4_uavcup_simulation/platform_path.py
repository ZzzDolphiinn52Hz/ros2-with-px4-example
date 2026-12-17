"""Speed ramp and path shape of the simulated moving deck."""

from __future__ import annotations

import math


PATHS = ('straight', 'loop')


def ramp_speed(elapsed_s: float, speed: float, accel: float) -> float:
    return max(0.0, min(speed, accel * elapsed_s))


def yaw_rate(distance_m: float, speed: float, path: str,
             side_m: float, radius_m: float) -> float:
    """Yaw rate (CCW positive) after travelling ``distance_m``.

    ``loop`` is a rounded square: a straight of ``side_m`` followed by a 90
    degree left corner of ``radius_m``, repeated.
    """
    if path not in PATHS:
        raise ValueError(f'path must be one of {PATHS}')
    if path == 'straight':
        return 0.0
    if side_m <= 0 or radius_m <= 0:
        raise ValueError('loop side and radius must be positive')
    corner = radius_m * math.pi / 2.0
    position = distance_m % (side_m + corner)
    return speed / radius_m if position >= side_m else 0.0
