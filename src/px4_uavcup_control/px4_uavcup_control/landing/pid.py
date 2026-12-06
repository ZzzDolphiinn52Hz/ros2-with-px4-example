"""Pure PID and frame helpers for ArUco precision landing."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


DOWN_CAMERA_OPTICAL_TO_BODY_FLU = np.array([
    [0.0, -1.0, 0.0],
    [-1.0, 0.0, 0.0],
    [0.0, 0.0, -1.0],
], dtype=np.float64)


def camera_target_to_body_flu(
        camera_xyz,
        rotation,
        camera_position_body=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Transform a camera-relative marker position into body FLU."""
    target = np.asarray(camera_xyz, dtype=np.float64)
    matrix = np.asarray(rotation, dtype=np.float64)
    camera_position = np.asarray(
        camera_position_body, dtype=np.float64)
    if (target.shape != (3,) or matrix.shape != (3, 3)
            or camera_position.shape != (3,)):
        raise ValueError('expected two 3-vectors and a 3x3 rotation')
    if (not np.all(np.isfinite(target))
            or not np.all(np.isfinite(matrix))
            or not np.all(np.isfinite(camera_position))):
        raise ValueError('landing geometry must be finite')
    return camera_position + matrix @ target


def marker_yaw_error(quaternion_xyzw, camera_to_body_rotation) -> float:
    """Signed body-FLU yaw needed to align body right with marker +X.

    The marker +X axis is the rightward edge of its printed coordinate frame.
    Project it onto the horizontal body plane; positive means turn left.
    """
    q = np.asarray(quaternion_xyzw, dtype=np.float64)
    rotation = np.asarray(camera_to_body_rotation, dtype=np.float64)
    if (q.shape != (4,) or rotation.shape != (3, 3)
            or not np.all(np.isfinite(q))
            or not np.all(np.isfinite(rotation))):
        raise ValueError('marker orientation and camera rotation must be finite')
    norm = np.linalg.norm(q)
    if norm < 1e-6 or abs(norm - 1.0) > 0.1:
        raise ValueError('marker quaternion must have unit length')
    x, y, z, w = q / norm
    marker_right_camera = np.array([
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + w * z),
        2.0 * (x * z - w * y),
    ])
    marker_right_body = rotation @ marker_right_camera
    horizontal_norm = math.hypot(*marker_right_body[:2])
    if horizontal_norm < 0.2:
        raise ValueError('marker right axis cannot define horizontal yaw')
    return math.atan2(marker_right_body[0], -marker_right_body[1])


def bounded_yaw_rate(error_rad: float, kp: float, deadband_rad: float,
                     maximum_rate_rad_s: float) -> float:
    """Proportional body-FLU yaw command with deadband and speed limit."""
    values = (error_rad, kp, deadband_rad, maximum_rate_rad_s)
    if (not all(math.isfinite(value) for value in values) or kp <= 0
            or deadband_rad < 0 or maximum_rate_rad_s <= 0):
        raise ValueError('invalid yaw controller inputs')
    if abs(error_rad) <= deadband_rad:
        return 0.0
    return max(-maximum_rate_rad_s,
               min(maximum_rate_rad_s, kp * error_rad))


def gripper_clearance_from_marker(
        camera_marker_distance_m: float,
        camera_to_gripper_vertical_m: float) -> float:
    """Estimate gripper clearance above a marker on the target surface."""
    values = (camera_marker_distance_m, camera_to_gripper_vertical_m)
    if not all(np.isfinite(value) and value >= 0.0 for value in values):
        raise ValueError('landing clearances must be finite and non-negative')
    return max(0.0, camera_marker_distance_m - camera_to_gripper_vertical_m)


def ready_for_blind_descent(
        gripper_clearance_m: float,
        horizontal_error_m: float,
        transition_clearance_m: float,
        maximum_horizontal_error_m: float) -> bool:
    """Return whether visual alignment is safe to hand off to blind descent."""
    values = (
        gripper_clearance_m,
        horizontal_error_m,
        transition_clearance_m,
        maximum_horizontal_error_m,
    )
    if not all(np.isfinite(value) and value >= 0.0 for value in values):
        raise ValueError('blind-descent gate values must be non-negative')
    return (
        gripper_clearance_m <= transition_clearance_m
        and horizontal_error_m <= maximum_horizontal_error_m)


def ready_for_visual_land(marker_distance_m: float,
                          horizontal_error_m: float, yaw_error_rad: float,
                          handoff_range_m: float,
                          maximum_horizontal_error_m: float,
                          maximum_yaw_error_rad: float) -> bool:
    """Require close, aligned visual tracking before PX4 Land handoff."""
    values = (marker_distance_m, horizontal_error_m, yaw_error_rad,
              handoff_range_m, maximum_horizontal_error_m,
              maximum_yaw_error_rad)
    if not all(np.isfinite(value) for value in values):
        raise ValueError('visual Land gate values must be finite')
    if (marker_distance_m <= 0 or horizontal_error_m < 0
            or handoff_range_m <= 0 or maximum_horizontal_error_m <= 0
            or maximum_yaw_error_rad <= 0):
        raise ValueError('visual Land gate distances must be positive')
    return (marker_distance_m <= handoff_range_m
            and horizontal_error_m <= maximum_horizontal_error_m
            and abs(yaw_error_rad) <= maximum_yaw_error_rad)


def ready_for_land_handoff(start_z_ned: float, current_z_ned: float,
                           descent_required_m: float, elapsed_s: float,
                           minimum_elapsed_s: float) -> bool:
    """Require measured downward progress before handing off to PX4 Land."""
    values = (start_z_ned, current_z_ned, descent_required_m,
              elapsed_s, minimum_elapsed_s)
    if (not all(np.isfinite(value) for value in values)
            or descent_required_m <= 0 or elapsed_s < 0
            or minimum_elapsed_s < 0):
        raise ValueError('invalid PX4 Land handoff inputs')
    return (elapsed_s >= minimum_elapsed_s
            and current_z_ned - start_z_ned >= descent_required_m)


@dataclass
class PidAxis:
    """Small PID with integral/output clamps and derivative on error."""

    kp: float
    ki: float
    kd: float
    integral_limit: float
    output_limit: float
    integral: float = 0.0
    previous_error: float | None = None

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error = None

    def update(self, error: float, dt: float) -> float:
        if not np.isfinite(error) or not np.isfinite(dt) or dt <= 0.0:
            raise ValueError(
                'PID error and dt must be finite; dt must be positive')
        self.integral = float(np.clip(
            self.integral + error * dt,
            -self.integral_limit, self.integral_limit))
        derivative = 0.0
        if self.previous_error is not None:
            derivative = (error - self.previous_error) / dt
        self.previous_error = error
        output = (
            self.kp * error + self.ki * self.integral
            + self.kd * derivative)
        return float(np.clip(output, -self.output_limit, self.output_limit))
