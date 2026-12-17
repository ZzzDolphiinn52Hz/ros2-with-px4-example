"""Estimate the horizontal motion of a landing target in local NED.

Pure NumPy, no ROS. Positions are ``[north, east]`` in metres and time is in
seconds. Two filters are provided: a constant-velocity Kalman filter and a
coordinated-turn (CTRV) extended Kalman filter for cornering targets. ``none``
is the no-filter baseline: the last measurement with zero velocity.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


MODELS = ('cv', 'ctrv', 'none')
# chi-square, 2 degrees of freedom, 99.9 %
DEFAULT_GATE = 13.8


@dataclass(frozen=True)
class Estimate:
    """Target state predicted to the requested time."""

    position: np.ndarray
    velocity: np.ndarray
    age_s: float
    position_std_m: float


class ConstantVelocityKF:
    """State ``[pn, pe, vn, ve]`` driven by white acceleration noise."""

    def __init__(self, accel_std: float, initial_speed_std: float = 1.5):
        self._accel_std = float(accel_std)
        self._initial_speed_std = float(initial_speed_std)
        self.x = None
        self.p = None

    def initialize(self, z, std: float) -> None:
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.p = np.diag([std ** 2, std ** 2,
                          self._initial_speed_std ** 2,
                          self._initial_speed_std ** 2])

    def predicted(self, dt: float):
        f = np.eye(4)
        f[0, 2] = f[1, 3] = dt
        g = np.array([[0.5 * dt * dt, 0.0], [0.0, 0.5 * dt * dt],
                      [dt, 0.0], [0.0, dt]])
        q = g @ g.T * self._accel_std ** 2
        return f @ self.x, f @ self.p @ f.T + q

    def position_velocity(self, x):
        return x[:2].copy(), x[2:].copy()


class CtrvEKF:
    """State ``[pn, pe, speed, course, turn_rate]``; course is atan2(ve, vn)."""

    def __init__(self, accel_std: float, yaw_accel_std: float):
        self._accel_std = float(accel_std)
        self._yaw_accel_std = float(yaw_accel_std)
        self.x = None
        self.p = None

    def initialize_from_cv(self, x, p) -> None:
        speed = math.hypot(x[2], x[3])
        course = math.atan2(x[3], x[2])
        self.x = np.array([x[0], x[1], speed, course, 0.0])
        jacobian = np.zeros((4, 4))
        jacobian[0, 0] = jacobian[1, 1] = 1.0
        jacobian[2, 2:] = [x[2] / speed, x[3] / speed]
        jacobian[3, 2:] = [-x[3] / speed ** 2, x[2] / speed ** 2]
        self.p = np.zeros((5, 5))
        self.p[:4, :4] = jacobian @ p @ jacobian.T
        self.p[4, 4] = 0.5 ** 2

    @staticmethod
    def _transition(x, dt):
        pn, pe, v, course, rate = x
        if abs(rate) > 1e-4:
            end = course + rate * dt
            pn += v / rate * (math.sin(end) - math.sin(course))
            pe += v / rate * (math.cos(course) - math.cos(end))
        else:
            pn += v * math.cos(course) * dt
            pe += v * math.sin(course) * dt
        return np.array([pn, pe, v, course + rate * dt, rate])

    def predicted(self, dt: float):
        state = self._transition(self.x, dt)
        f = np.zeros((5, 5))
        for i in range(5):
            step = np.zeros(5)
            step[i] = 1e-5
            f[:, i] = (self._transition(self.x + step, dt)
                       - self._transition(self.x - step, dt)) / 2e-5
        course = self.x[3]
        g = np.array([
            [0.5 * dt * dt * math.cos(course), 0.0],
            [0.5 * dt * dt * math.sin(course), 0.0],
            [dt, 0.0],
            [0.0, 0.5 * dt * dt],
            [0.0, dt],
        ])
        noise = np.diag([self._accel_std ** 2, self._yaw_accel_std ** 2])
        return state, f @ self.p @ f.T + g @ noise @ g.T

    def position_velocity(self, x):
        velocity = np.array([x[2] * math.cos(x[3]), x[2] * math.sin(x[3])])
        return x[:2].copy(), velocity


def _correct(x, p, z, std):
    h = np.zeros((2, x.size))
    h[0, 0] = h[1, 1] = 1.0
    r = np.eye(2) * std ** 2
    innovation = z - x[:2]
    s = h @ p @ h.T + r
    gain = p @ h.T @ np.linalg.inv(s)
    x_new = x + gain @ innovation
    # Joseph form keeps the covariance symmetric and positive.
    residual = np.eye(x.size) - gain @ h
    p_new = residual @ p @ residual.T + gain @ r @ gain.T
    return x_new, p_new


def _distance_squared(x, p, z, std):
    innovation = z - x[:2]
    s = p[:2, :2] + np.eye(2) * std ** 2
    return float(innovation @ np.linalg.solve(s, innovation))


class TargetTracker:
    """Filter selection, outlier gating and prediction between detections.

    With ``ctrv`` the constant-velocity filter keeps running alongside: the
    turn model has no defined course for a stationary target, so it is started
    from the CV state above ``turn_start_speed`` and dropped again below
    ``turn_stop_speed``.
    """

    def __init__(self, model: str = 'cv', accel_std: float = 1.0,
                 yaw_accel_std: float = 1.0, gate: float = DEFAULT_GATE,
                 max_rejects: int = 5, turn_start_speed: float = 0.25,
                 turn_stop_speed: float = 0.12):
        if model not in MODELS:
            raise ValueError(f'filter model must be one of {MODELS}')
        if min(accel_std, yaw_accel_std, gate) <= 0 or max_rejects <= 0:
            raise ValueError('filter noise, gate and reject limit must be positive')
        self.model = model
        self._cv = ConstantVelocityKF(accel_std)
        self._ctrv = CtrvEKF(accel_std, yaw_accel_std)
        self._gate = float(gate)
        self._max_rejects = int(max_rejects)
        self._turn_start = float(turn_start_speed)
        self._turn_stop = float(turn_stop_speed)
        self.reset()

    def reset(self) -> None:
        self._time = None
        self._turning = False
        self._rejects = 0
        self._last = None
        self._last_std = float('nan')
        self.updates = 0

    @property
    def initialized(self) -> bool:
        return self._time is not None

    def update(self, t_s: float, z, std_m: float) -> bool:
        """Fuse one position measurement; return False if it was not used."""
        z = np.asarray(z, dtype=np.float64)
        if (z.shape != (2,) or not np.all(np.isfinite(z))
                or not math.isfinite(t_s) or not std_m > 0):
            return False
        if self._time is not None and t_s < self._time:
            return False
        if self.model == 'none' or self._time is None:
            self._initialize(t_s, z, std_m)
            return True
        dt = t_s - self._time
        x, p = self._cv.predicted(dt)
        if self._turning:
            turn_x, turn_p = self._ctrv.predicted(dt)
            distance = _distance_squared(turn_x, turn_p, z, std_m)
        else:
            distance = _distance_squared(x, p, z, std_m)
        if distance > self._gate:
            self._rejects += 1
            if self._rejects >= self._max_rejects:
                self._initialize(t_s, z, std_m)
                return True
            return False
        self._rejects = 0
        self._cv.x, self._cv.p = _correct(x, p, z, std_m)
        if self._turning:
            self._ctrv.x, self._ctrv.p = _correct(turn_x, turn_p, z, std_m)
        self._time = t_s
        self.updates += 1
        self._select_turn_model()
        return True

    def _initialize(self, t_s, z, std_m) -> None:
        self._cv.initialize(z, std_m)
        self._last_std = float(std_m)
        self._time = t_s
        self._turning = False
        self._rejects = 0
        self.updates = self.updates + 1 if self.model == 'none' else 1

    def _select_turn_model(self) -> None:
        if self.model != 'ctrv':
            return
        speed = math.hypot(*self._cv.x[2:])
        if not self._turning and speed > self._turn_start and self.updates >= 8:
            self._ctrv.initialize_from_cv(self._cv.x, self._cv.p)
            self._turning = True
        elif self._turning and speed < self._turn_stop:
            self._turning = False

    def estimate(self, t_s: float):
        """Predict to ``t_s`` without changing the filter."""
        if self._time is None:
            return None
        dt = max(0.0, t_s - self._time)
        if self.model == 'none':
            return Estimate(self._cv.x[:2].copy(), np.zeros(2), dt,
                            self._last_std)
        active = self._ctrv if self._turning else self._cv
        x, p = active.predicted(dt)
        position, velocity = active.position_velocity(x)
        std = math.sqrt(max(0.0, float(np.max(np.linalg.eigvalsh(p[:2, :2])))))
        return Estimate(position, velocity, dt, std)
