"""Frames, vehicle history, command law and states for target following."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math

import numpy as np


class FollowState(str, Enum):
    IDLE = 'idle'
    SEARCH = 'search'          # waiting for detections, no motion
    TRACKING = 'tracking'      # fresh measurements
    COASTING = 'coasting'      # following the prediction
    REACQUIRE = 'reacquire'    # target lost: climb and search
    LANDED = 'landed'          # disarmed on the target


def next_follow_state(state: FollowState, confirmed: bool, age_s: float,
                      position_std_m: float, fresh_s: float,
                      max_coast_s: float, max_std_m: float) -> FollowState:
    """Advance the follower from the age and uncertainty of the estimate."""
    if state is FollowState.IDLE:
        return state
    if state in (FollowState.SEARCH, FollowState.REACQUIRE):
        return (FollowState.TRACKING
                if confirmed and age_s <= fresh_s else state)
    if age_s > max_coast_s or position_std_m > max_std_m:
        return FollowState.REACQUIRE
    return FollowState.TRACKING if age_s <= fresh_s else FollowState.COASTING


def quaternion_matrix_wxyz(q) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    norm = np.linalg.norm(q)
    if q.shape != (4,) or not np.all(np.isfinite(q)) or norm < 1e-6:
        raise ValueError('invalid quaternion')
    w, x, y, z = q / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def heading_from_quaternion_wxyz(q) -> float:
    matrix = quaternion_matrix_wxyz(q)
    return math.atan2(matrix[1, 0], matrix[0, 0])


def offset_marker_point(camera_xyz, quaternion_xyzw, offset_marker) -> np.ndarray:
    """Move a marker measurement to another point fixed in the marker frame."""
    x, y, z, w = quaternion_xyzw
    rotation = quaternion_matrix_wxyz((w, x, y, z))
    point = np.asarray(camera_xyz, dtype=np.float64)
    return point + rotation @ np.asarray(offset_marker, dtype=np.float64)


def target_ned(camera_xyz, camera_to_body_flu, camera_position_body_flu,
               vehicle_q_wxyz, vehicle_ned) -> np.ndarray:
    """Camera-relative point to PX4 local NED, including roll and pitch."""
    flu = (np.asarray(camera_position_body_flu, dtype=np.float64)
           + np.asarray(camera_to_body_flu, dtype=np.float64)
           @ np.asarray(camera_xyz, dtype=np.float64))
    frd = flu * np.array([1.0, -1.0, -1.0])
    result = (np.asarray(vehicle_ned, dtype=np.float64)
              + quaternion_matrix_wxyz(vehicle_q_wxyz) @ frd)
    if not np.all(np.isfinite(result)):
        raise ValueError('target position is not finite')
    return result


def ned_velocity_to_body_flu(north: float, east: float, heading: float):
    """Inverse of the adapter's body-FLU to NED horizontal rotation."""
    c, s = math.cos(heading), math.sin(heading)
    return c * north + s * east, s * north - c * east


class History:
    """Time-stamped vectors with linear interpolation."""

    def __init__(self, keep_s: float = 2.0, max_gap_s: float = 0.2):
        self._keep_ns = int(keep_s * 1e9)
        self._gap_ns = int(max_gap_s * 1e9)
        self._items = deque()

    def clear(self) -> None:
        self._items.clear()

    def push(self, t_ns: int, values) -> None:
        values = np.asarray(values, dtype=np.float64)
        if not np.all(np.isfinite(values)):
            return
        if self._items and t_ns <= self._items[-1][0]:
            if t_ns < self._items[-1][0]:
                self._items.clear()
            else:
                self._items.pop()
        self._items.append((t_ns, values))
        while self._items and t_ns - self._items[0][0] > self._keep_ns:
            self._items.popleft()

    def lookup(self, t_ns: int):
        """Interpolated value at ``t_ns`` or None when it is not covered."""
        if not self._items:
            return None
        newest_t, newest = self._items[-1]
        if t_ns >= newest_t:
            return newest if t_ns - newest_t <= self._gap_ns else None
        for index in range(len(self._items) - 2, -1, -1):
            t0, v0 = self._items[index]
            if t0 <= t_ns:
                t1, v1 = self._items[index + 1]
                if t1 - t0 > self._gap_ns:
                    return None
                return v0 + (v1 - v0) * ((t_ns - t0) / (t1 - t0))
        return None


@dataclass
class FollowController:
    """Target-velocity feed-forward plus PID on relative position, in NED."""

    kp: float
    ki: float
    kd: float
    integral_limit_m_s: float
    max_speed_m_s: float

    def __post_init__(self):
        if self.max_speed_m_s <= 0 or min(
                self.kp, self.ki, self.kd, self.integral_limit_m_s) < 0:
            raise ValueError('follow gains must be non-negative, speed positive')
        self.reset()

    def reset(self) -> None:
        self.integral = np.zeros(2)

    def update(self, error, target_velocity, vehicle_velocity, dt: float,
               integrate: bool) -> np.ndarray:
        error = np.asarray(error, dtype=np.float64)
        target_velocity = np.asarray(target_velocity, dtype=np.float64)
        vehicle_velocity = np.asarray(vehicle_velocity, dtype=np.float64)
        if integrate and self.ki > 0 and dt > 0:
            self.integral = _limit(self.integral + self.ki * error * dt,
                                   self.integral_limit_m_s)
        command = (target_velocity + self.kp * error + self.integral
                   + self.kd * (target_velocity - vehicle_velocity))
        return _limit(command, self.max_speed_m_s)


def _limit(vector, maximum: float) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm <= maximum or norm == 0.0:
        return vector
    return vector * (maximum / norm)


class LandingPhase(str, Enum):
    APPROACH = 'approach'    # descend while aligned
    COMMIT = 'commit'        # final drop, following the prediction
    TOUCHDOWN = 'touchdown'  # contact seen: hold down and disarm


@dataclass(frozen=True)
class LandingConfig:
    """Heights are body origin above the landing marker, positive up."""

    approach_speed_m_s: float = 0.35
    climb_speed_m_s: float = 0.5
    # Below this height a missed detection climbs at once: the image covers
    # too little ground to wait for the marker to come back.
    low_height_m: float = 1.0
    commit_speed_m_s: float = 0.35
    align_radius_m: float = 0.15
    # Higher up, more error is allowed while descending: a cone of this
    # slope (error / height) around the target.
    align_cone: float = 0.2
    commit_radius_m: float = 0.10
    commit_relative_speed_m_s: float = 0.25
    commit_height_m: float = 0.6
    # Body origin height with the legs on the deck (x500 SITL geometry).
    touchdown_height_m: float = 0.18
    touchdown_margin_m: float = 0.07
    contact_speed_m_s: float = 0.08
    contact_confirm_s: float = 0.25
    abort_radius_m: float = 0.22
    commit_timeout_s: float = 4.0

    def validate(self) -> None:
        values = list(vars(self).values())
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('landing settings must be positive')
        if not (self.commit_radius_m <= self.align_radius_m
                and self.touchdown_height_m + self.touchdown_margin_m
                < self.commit_height_m):
            raise ValueError('landing radii or heights are inconsistent')


class LandingSequence:
    """Decide the vertical command and phase of a moving-deck landing."""

    def __init__(self, config: LandingConfig):
        config.validate()
        self.config = config
        self.reset()

    def reset(self) -> None:
        self.phase = LandingPhase.APPROACH
        self.aborts = 0
        self._commit_started = None
        self._contact_since = None

    def update(self, t: float, height: float, error: float,
               relative_speed: float, sink_speed: float, fresh: bool,
               ground_contact: bool, landed: bool) -> float:
        """Return the upward velocity command; ``phase`` may change."""
        c = self.config
        if self.phase is LandingPhase.TOUCHDOWN:
            return -c.commit_speed_m_s
        if self.phase is LandingPhase.COMMIT:
            return self._commit(t, height, error, sink_speed,
                                ground_contact, landed)
        if not fresh:
            return c.climb_speed_m_s if height < c.low_height_m else 0.0
        low = height < c.commit_height_m - 0.05
        if error > max(c.align_radius_m, c.align_cone * height):
            return c.climb_speed_m_s if low else 0.0
        if height > c.commit_height_m + 0.02:
            return -min(c.approach_speed_m_s,
                        0.8 * (height - c.commit_height_m) + 0.05)
        if (error <= c.commit_radius_m
                and relative_speed <= c.commit_relative_speed_m_s):
            self.phase = LandingPhase.COMMIT
            self._commit_started = t
            self._contact_since = None
            return -c.commit_speed_m_s
        return c.climb_speed_m_s if low else 0.0

    def _commit(self, t, height, error, sink_speed, ground_contact, landed):
        c = self.config
        near = height <= c.touchdown_height_m + c.touchdown_margin_m
        contact = near and (
            ground_contact or sink_speed < c.contact_speed_m_s
            or height <= c.touchdown_height_m + 0.01)
        if not contact:
            self._contact_since = None
        elif self._contact_since is None:
            self._contact_since = t
        if landed or (self._contact_since is not None
                      and t - self._contact_since >= c.contact_confirm_s):
            self.phase = LandingPhase.TOUCHDOWN
        elif ((not near and error > c.abort_radius_m)
              or t - self._commit_started > c.commit_timeout_s):
            self.phase = LandingPhase.APPROACH
            self.aborts += 1
            return c.climb_speed_m_s
        return -c.commit_speed_m_s
