#!/usr/bin/env python3
"""Opt-in ArUco landing machine that publishes bounded body-FLU cmd_vel."""

from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, Twist
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from rosgraph_msgs.msg import Clock

from .capture_clock import CaptureClock, stamp_ns

from .landing_state import (
    LandingState,
    approach_height_m,
    can_start_landing,
    can_switch_to_secondary,
    lock_state_from_frames,
    on_marker_stale,
    publishes_command,
    uses_marker,
)
from .pid import (
    DOWN_CAMERA_OPTICAL_TO_BODY_FLU,
    PidAxis,
    bounded_yaw_rate,
    camera_target_to_body_flu,
    gripper_clearance_from_marker,
    marker_yaw_error,
    ready_for_land_handoff,
    ready_for_blind_descent,
    ready_for_visual_land,
)
from .touchdown import TouchdownConfig, TouchdownDetector


class ArucoLandingPidNode(Node):
    """Search and visually approach, then use the configured Land handoff."""

    def __init__(self) -> None:
        super().__init__('aruco_landing_pid')
        self.declare_parameter('enabled', False)
        self.declare_parameter('target_pose_topic', '/uav/aruco/target_pose')
        self.declare_parameter('secondary_pose_topic', '')
        self.declare_parameter('secondary_switch_distance_m', 0.5)
        self.declare_parameter('secondary_confirmation_frames', 3)
        self.declare_parameter('secondary_switch_fresh_s', 0.35)
        self.declare_parameter('cmd_vel_topic', '/aruco_land/cmd_vel')
        self.declare_parameter(
            'land_detected_topic', '/fmu/out/vehicle_land_detected')
        self.declare_parameter(
            'local_position_topic', '/fmu/out/vehicle_local_position_v1')
        self.declare_parameter(
            'vehicle_status_topic', '/fmu/out/vehicle_status_v1')
        self.declare_parameter(
            'latch_xy_yaw_service', '/cmd_vel_to_px4/latch_xy_yaw')
        self.declare_parameter(
            'release_xy_yaw_service', '/cmd_vel_to_px4/release_xy_yaw')
        self.declare_parameter(
            'disarm_service', '/cmd_vel_to_px4/request_disarm')
        self.declare_parameter(
            'request_land_service', '/cmd_vel_to_px4/request_land')
        self.declare_parameter('px4_land_handoff_enabled', False)
        self.declare_parameter('visual_land_handoff_enabled', False)
        self.declare_parameter('visual_land_handoff_range_m', 0.18)
        self.declare_parameter('px4_land_handoff_descent_m', 0.15)
        self.declare_parameter('px4_land_handoff_min_duration_s', 1.0)
        self.declare_parameter('px4_land_mode_timeout_s', 3.0)
        self.declare_parameter('px4_landed_timeout_s', 15.0)
        # SITL visual final descent only: PX4 cannot report ground_contact
        # while Offboard commands less than 1.1 * LNDMC_Z_VEL_MAX, so the
        # PID confirms a sustained stalled descent before requesting Land.
        defaults = TouchdownConfig()
        self.declare_parameter('touchdown_window_s', defaults.window_s)
        self.declare_parameter('touchdown_confirm_s', defaults.confirm_s)
        self.declare_parameter(
            'touchdown_min_elapsed_s', defaults.min_elapsed_s)
        self.declare_parameter('touchdown_stall_ratio', defaults.stall_ratio)
        self.declare_parameter('touchdown_max_vertical_speed_m_s',
                               defaults.max_vertical_speed_m_s)
        self.declare_parameter('touchdown_max_horizontal_speed_m_s',
                               defaults.max_horizontal_speed_m_s)
        self.declare_parameter(
            'touchdown_min_progress_m', defaults.min_progress_m)
        self.declare_parameter(
            'touchdown_min_progress_ratio', defaults.min_progress_ratio)
        self.declare_parameter(
            'touchdown_max_sample_gap_s', defaults.max_sample_gap_s)
        self.declare_parameter('touchdown_marker_veto_clearance_m',
                               defaults.marker_veto_clearance_m)
        self.declare_parameter('visual_final_descent_timeout_s', 30.0)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('marker_timeout_s', 2.0)
        self.declare_parameter('capture_clock_topic', '')
        self.declare_parameter('latch_timeout_s', 1.0)
        self.declare_parameter('lock_confirmation_frames', 5)
        self.declare_parameter('horizontal_kp', 0.55)
        self.declare_parameter('horizontal_ki', 0.02)
        self.declare_parameter('horizontal_kd', 0.08)
        self.declare_parameter('horizontal_integral_limit_m_s', 0.3)
        self.declare_parameter('maximum_horizontal_speed_m_s', 0.35)
        self.declare_parameter('horizontal_deadband_m', 0.025)
        self.declare_parameter('yaw_kp_rad_s_per_rad', 0.6)
        self.declare_parameter('maximum_yaw_rate_rad_s', 0.25)
        self.declare_parameter('yaw_deadband_rad', 0.04)
        self.declare_parameter('blind_transition_yaw_tolerance_rad', 0.12)
        self.declare_parameter('descent_alignment_radius_m', 0.15)
        self.declare_parameter('vertical_kp', 0.35)
        self.declare_parameter('maximum_descent_speed_m_s', 0.20)
        self.declare_parameter('secondary_maximum_descent_speed_m_s', 0.20)
        self.declare_parameter('final_marker_distance_m', 0.35)
        self.declare_parameter('camera_to_gripper_vertical_m', 0.0)
        self.declare_parameter('blind_transition_agl_m', 0.30)
        self.declare_parameter('blind_transition_alignment_radius_m', 0.08)
        self.declare_parameter('blind_transition_confirmation_frames', 5)
        self.declare_parameter('blind_descent_speed_m_s', 0.10)
        self.declare_parameter('touchdown_descent_speed_m_s', 0.05)
        self.declare_parameter('maximum_blind_descent_duration_s', 12.0)
        self.declare_parameter(
            'camera_to_body_flu_rotation',
            DOWN_CAMERA_OPTICAL_TO_BODY_FLU.reshape(-1).tolist())
        self.declare_parameter(
            'camera_position_body_flu_m', [0.0, 0.0, 0.0])

        self._marker_timeout = float(
            self.get_parameter('marker_timeout_s').value)
        self._secondary_topic = str(self.get_parameter('secondary_pose_topic').value)
        self._switch_distance = float(self.get_parameter('secondary_switch_distance_m').value)
        self._secondary_required_frames = int(
            self.get_parameter('secondary_confirmation_frames').value)
        self._secondary_fresh_s = float(
            self.get_parameter('secondary_switch_fresh_s').value)
        if self._secondary_topic and (not math.isfinite(self._switch_distance)
                                      or self._switch_distance <= 0
                                      or self._secondary_required_frames <= 0
                                      or not 0 < self._secondary_fresh_s < self._marker_timeout):
            raise ValueError('secondary switch settings are invalid')
        self._latch_timeout = float(
            self.get_parameter('latch_timeout_s').value)
        self._deadband = float(
            self.get_parameter('horizontal_deadband_m').value)
        self._alignment_radius = float(
            self.get_parameter('descent_alignment_radius_m').value)
        self._yaw_kp = float(self.get_parameter('yaw_kp_rad_s_per_rad').value)
        self._maximum_yaw_rate = float(
            self.get_parameter('maximum_yaw_rate_rad_s').value)
        self._yaw_deadband = float(
            self.get_parameter('yaw_deadband_rad').value)
        self._blind_yaw_tolerance = float(self.get_parameter(
            'blind_transition_yaw_tolerance_rad').value)
        self._vertical_kp = float(self.get_parameter('vertical_kp').value)
        self._maximum_descent = float(
            self.get_parameter('maximum_descent_speed_m_s').value)
        self._secondary_maximum_descent = float(
            self.get_parameter('secondary_maximum_descent_speed_m_s').value)
        self._final_distance = float(
            self.get_parameter('final_marker_distance_m').value)
        self._lock_confirmation_frames = int(
            self.get_parameter('lock_confirmation_frames').value)
        self._camera_to_gripper_vertical = float(
            self.get_parameter('camera_to_gripper_vertical_m').value)
        self._blind_transition_agl = float(
            self.get_parameter('blind_transition_agl_m').value)
        self._blind_alignment_radius = float(self.get_parameter(
            'blind_transition_alignment_radius_m').value)
        self._blind_confirmation_frames = int(self.get_parameter(
            'blind_transition_confirmation_frames').value)
        self._blind_descent_speed = float(
            self.get_parameter('blind_descent_speed_m_s').value)
        self._touchdown_descent_speed = float(
            self.get_parameter('touchdown_descent_speed_m_s').value)
        self._maximum_blind_duration = float(self.get_parameter(
            'maximum_blind_descent_duration_s').value)
        self._land_handoff_enabled = bool(self.get_parameter(
            'px4_land_handoff_enabled').value)
        self._visual_land_enabled = bool(self.get_parameter(
            'visual_land_handoff_enabled').value)
        self._visual_land_range = float(self.get_parameter(
            'visual_land_handoff_range_m').value)
        self._land_handoff_descent = float(self.get_parameter(
            'px4_land_handoff_descent_m').value)
        self._land_handoff_min_duration = float(self.get_parameter(
            'px4_land_handoff_min_duration_s').value)
        self._land_mode_timeout = float(self.get_parameter(
            'px4_land_mode_timeout_s').value)
        self._landed_timeout = float(self.get_parameter(
            'px4_landed_timeout_s').value)
        self._touchdown_config = TouchdownConfig(
            window_s=float(self.get_parameter('touchdown_window_s').value),
            confirm_s=float(self.get_parameter('touchdown_confirm_s').value),
            min_elapsed_s=float(
                self.get_parameter('touchdown_min_elapsed_s').value),
            stall_ratio=float(
                self.get_parameter('touchdown_stall_ratio').value),
            max_vertical_speed_m_s=float(self.get_parameter(
                'touchdown_max_vertical_speed_m_s').value),
            max_horizontal_speed_m_s=float(self.get_parameter(
                'touchdown_max_horizontal_speed_m_s').value),
            min_progress_m=float(
                self.get_parameter('touchdown_min_progress_m').value),
            min_progress_ratio=float(
                self.get_parameter('touchdown_min_progress_ratio').value),
            max_sample_gap_s=float(
                self.get_parameter('touchdown_max_sample_gap_s').value),
            marker_veto_clearance_m=float(self.get_parameter(
                'touchdown_marker_veto_clearance_m').value),
        )
        self._final_descent_timeout = float(self.get_parameter(
            'visual_final_descent_timeout_s').value)
        self._rotation = np.asarray(
            self.get_parameter('camera_to_body_flu_rotation').value,
            dtype=np.float64).reshape(3, 3)
        self._camera_position = np.asarray(
            self.get_parameter('camera_position_body_flu_m').value,
            dtype=np.float64)
        if (self._camera_position.shape != (3,)
                or not np.all(np.isfinite(self._camera_position))):
            raise ValueError(
                'camera_position_body_flu_m must contain 3 finite values')
        rate = float(self.get_parameter('publish_rate_hz').value)
        self._validate_parameters(rate)

        pid_args = dict(
            kp=float(self.get_parameter('horizontal_kp').value),
            ki=float(self.get_parameter('horizontal_ki').value),
            kd=float(self.get_parameter('horizontal_kd').value),
            integral_limit=float(self.get_parameter(
                'horizontal_integral_limit_m_s').value),
            output_limit=float(self.get_parameter(
                'maximum_horizontal_speed_m_s').value),
        )
        self._forward_pid = PidAxis(**pid_args)
        self._left_pid = PidAxis(**pid_args)
        self._command = Twist()
        self._last_pose_time = float('-inf')
        self._last_capture_ns = None
        self._active_target_id = 0
        self._secondary_pose = None
        self._secondary_pose_time = float('-inf')
        self._secondary_frames = 0
        clock_topic = str(self.get_parameter('capture_clock_topic').value)
        self._capture_clock = CaptureClock() if clock_topic else None
        if self._capture_clock is not None:
            self.create_subscription(Clock, clock_topic, self._on_capture_clock, 1)
        self._last_pid_time = None
        self._horizontal_error = float('nan')
        self._yaw_error = float('nan')
        self._marker_distance = float('nan')
        self._gripper_clearance = float('nan')
        self._approach_height = float('nan')
        self._consecutive_pose_frames = 0
        self._blind_gate_frames = 0
        self._blind_started_at = None
        self._blind_start_z = None
        self._local_z = None
        self._local_z_received_at = float('-inf')
        self._z_reset_counter = None
        self._nav_state = None
        self._land_future = None
        self._land_requested_at = None
        self._latch_future = None
        self._latch_started_at = None
        self._disarm_requested = False
        self._ground_contact = False
        self._landed = False
        self._touchdown = TouchdownDetector(self._touchdown_config)
        self._final_marker_clearance = float('nan')
        self._final_marker_time = float('-inf')
        self._land_request_reason = ''
        self._dist_bottom_valid = False
        self._dist_bottom = float('nan')
        self._approach_substate = ''
        self._abort_reason = ''
        self._enabled = bool(self.get_parameter('enabled').value)
        # Enabling only prepares the controller. A distinct start_landing
        # request is always required before it can publish motion commands.
        self._state = LandingState.IDLE

        self._commands = self.create_publisher(
            Twist, str(self.get_parameter('cmd_vel_topic').value), 10)
        self._state_pub = self.create_publisher(
            String, '/uav/aruco/landing_state', 10)
        self._status = self.create_publisher(
            DiagnosticArray, '/uav/aruco/landing_status', 10)
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter('target_pose_topic').value),
            self._on_pose, 10)
        if self._secondary_topic:
            self.create_subscription(PoseStamped, self._secondary_topic,
                                     self._on_secondary_pose, 10)
        px4_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            VehicleLandDetected,
            str(self.get_parameter('land_detected_topic').value),
            self._on_land_detected,
            px4_qos)
        self.create_subscription(
            VehicleLocalPosition,
            str(self.get_parameter('local_position_topic').value),
            self._on_local_position,
            px4_qos)
        self.create_subscription(
            VehicleStatus, str(self.get_parameter('vehicle_status_topic').value),
            self._on_vehicle_status, px4_qos)
        self._latch_client = self.create_client(
            Trigger, str(self.get_parameter('latch_xy_yaw_service').value))
        self._release_client = self.create_client(
            Trigger, str(self.get_parameter('release_xy_yaw_service').value))
        self._disarm_client = self.create_client(
            Trigger, str(self.get_parameter('disarm_service').value))
        self._land_client = self.create_client(
            Trigger, str(self.get_parameter('request_land_service').value))
        self.create_service(SetBool, '~/enable', self._on_enable)
        self.create_service(Trigger, '~/start_landing', self._on_start_landing)
        self.create_service(Trigger, '~/abort', self._on_abort)
        self.create_timer(1.0 / rate, self._publish)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().warning(
            f'ArUco landing enabled={self._enabled} '
            f'state={self._state.value}; it only publishes '
            'bounded cmd_vel on /aruco_land/cmd_vel and never creates a '
            'second PX4 command path. start_landing does not request Offboard. '
            f'camera_position_body_flu_m={self._camera_position.tolist()}')

    def _validate_parameters(self, rate: float) -> None:
        positive = {
            'publish_rate_hz': rate,
            'marker_timeout_s': self._marker_timeout,
            'latch_timeout_s': self._latch_timeout,
            'descent_alignment_radius_m': self._alignment_radius,
            'vertical_kp': self._vertical_kp,
            'maximum_descent_speed_m_s': self._maximum_descent,
            'secondary_maximum_descent_speed_m_s': self._secondary_maximum_descent,
            'final_marker_distance_m': self._final_distance,
            'blind_transition_agl_m': self._blind_transition_agl,
            'blind_transition_alignment_radius_m':
                self._blind_alignment_radius,
            'blind_descent_speed_m_s': self._blind_descent_speed,
            'touchdown_descent_speed_m_s': self._touchdown_descent_speed,
            'maximum_blind_descent_duration_s': self._maximum_blind_duration,
            'px4_land_handoff_descent_m': self._land_handoff_descent,
            'px4_land_mode_timeout_s': self._land_mode_timeout,
            'px4_landed_timeout_s': self._landed_timeout,
            'visual_land_handoff_range_m': self._visual_land_range,
            'yaw_kp_rad_s_per_rad': self._yaw_kp,
            'maximum_yaw_rate_rad_s': self._maximum_yaw_rate,
            'blind_transition_yaw_tolerance_rad': self._blind_yaw_tolerance,
            'visual_final_descent_timeout_s': self._final_descent_timeout,
        }
        for name, value in positive.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        if self._deadband < 0.0 or not math.isfinite(self._deadband):
            raise ValueError(
                'horizontal_deadband_m must be finite and non-negative')
        if not 0.0 <= self._yaw_deadband < self._blind_yaw_tolerance:
            raise ValueError('yaw deadband must be below blind yaw tolerance')
        if (self._camera_to_gripper_vertical < 0.0
                or not math.isfinite(self._camera_to_gripper_vertical)):
            raise ValueError(
                'camera_to_gripper_vertical_m must be finite and non-negative')
        if self._lock_confirmation_frames <= 0:
            raise ValueError('lock_confirmation_frames must be positive')
        if self._blind_confirmation_frames <= 0:
            raise ValueError(
                'blind_transition_confirmation_frames must be positive')
        if self._touchdown_descent_speed > self._blind_descent_speed:
            raise ValueError(
                'touchdown_descent_speed_m_s must not exceed '
                'blind_descent_speed_m_s')
        if (not math.isfinite(self._land_handoff_min_duration)
                or self._land_handoff_min_duration < 0):
            raise ValueError('px4_land_handoff_min_duration_s must be non-negative')
        self._touchdown_config.validate()
        minimum_touchdown_time = (
            self._touchdown_config.min_elapsed_s
            + self._touchdown_config.window_s
            + self._touchdown_config.confirm_s)
        if self._final_descent_timeout <= minimum_touchdown_time:
            raise ValueError(
                'visual_final_descent_timeout_s must exceed the touchdown '
                'elapsed, window and confirmation times')
        if self._land_handoff_descent >= self._blind_transition_agl:
            raise ValueError('PX4 Land handoff must leave positive clearance')
        if self._visual_land_enabled and (
                not self._secondary_topic or not self._land_handoff_enabled
                or self._visual_land_range <= self._camera_to_gripper_vertical):
            raise ValueError(
                'visual Land needs ID 1, PX4 Land enabled and a handoff '
                'range above camera-to-gripper height')

    def _on_enable(self, request, response):
        if request.data:
            if self._enabled:
                response.success = True
                response.message = f'Already enabled in {self._state.value}'
                return response
            self._enabled = True
            self._enter_idle()
            response.success = True
            response.message = (
                'ArUco landing enabled; waiting for explicit start_landing')
        else:
            self._enabled = False
            self._enter_idle()
            response.success = True
            response.message = 'ArUco landing disabled and idle'
        self.get_logger().warning(response.message)
        return response

    def _on_start_landing(self, request, response):
        del request
        if not can_start_landing(self._enabled, self._state):
            response.success = False
            response.message = (
                'landing controller is disabled; enable it first'
                if not self._enabled
                else f'landing already active in state {self._state.value}')
            return response
        self._enter_search('start_landing')
        response.success = True
        response.message = (
            'landing started: SEARCH; PX4 mode is unchanged')
        self.get_logger().warning(response.message)
        return response

    def _on_abort(self, request, response):
        del request
        if self._state is LandingState.IDLE:
            response.success = True
            response.message = 'already idle'
            return response
        if self._state is LandingState.COMPLETE:
            response.success = True
            response.message = 'landing already complete'
            return response
        px4_land_active = self._state is LandingState.PX4_LAND
        self._abort('operator abort')
        response.success = True
        response.message = (
            'PID stopped; PX4 Land remains active, use QGC to change mode'
            if px4_land_active
            else 'landing aborted; publishing zero cmd_vel')
        return response

    def _enter_idle(self) -> None:
        self._state = LandingState.IDLE
        self._reset_session()
        self._call_trigger(self._release_client)

    def _enter_search(self, reason: str) -> None:
        self._call_trigger(self._release_client)
        self._reset_session()
        self._state = LandingState.SEARCH
        self.get_logger().warning(f'Landing SEARCH ({reason})')

    def _reset_controller(self) -> None:
        self._forward_pid.reset()
        self._left_pid.reset()
        self._command = Twist()
        self._last_pid_time = None

    def _reset_session(self) -> None:
        self._reset_controller()
        self._last_pose_time = float('-inf')
        self._last_capture_ns = None
        self._active_target_id = 0
        self._secondary_pose = None
        self._secondary_pose_time = float('-inf')
        self._secondary_frames = 0
        self._horizontal_error = float('nan')
        self._yaw_error = float('nan')
        self._marker_distance = float('nan')
        self._gripper_clearance = float('nan')
        self._approach_height = float('nan')
        self._consecutive_pose_frames = 0
        self._blind_gate_frames = 0
        self._blind_started_at = None
        self._blind_start_z = None
        self._land_future = None
        self._land_requested_at = None
        self._latch_future = None
        self._latch_started_at = None
        self._disarm_requested = False
        self._approach_substate = ''
        self._abort_reason = ''
        self._touchdown.reset()
        self._final_marker_clearance = float('nan')
        self._final_marker_time = float('-inf')
        self._land_request_reason = ''

    def _call_trigger(self, client) -> None:
        if client.service_is_ready():
            client.call_async(Trigger.Request())

    def _on_local_position(self, message: VehicleLocalPosition) -> None:
        self._dist_bottom_valid = bool(message.dist_bottom_valid)
        self._dist_bottom = float(message.dist_bottom)
        if message.z_valid and math.isfinite(float(message.z)):
            if (self._z_reset_counter is not None
                    and int(message.z_reset_counter) != self._z_reset_counter
                    and self._state in (
                        LandingState.BLIND_FINAL_DESCENT,
                        LandingState.VISUAL_FINAL_DESCENT)):
                self._abort('local Z reset during blind descent')
            self._local_z = float(message.z)
            self._local_z_received_at = time.monotonic()
            self._z_reset_counter = int(message.z_reset_counter)
        self._update_touchdown(message)

    def _update_touchdown(self, message: VehicleLocalPosition) -> None:
        """Feed PX4 local position into the SITL stalled-descent check."""
        if (self._state is not LandingState.VISUAL_FINAL_DESCENT
                or self._land_future is not None
                or not self._touchdown.active):
            return
        now = time.monotonic()
        marker_clearance = (
            self._final_marker_clearance
            if now - self._final_marker_time <= self._secondary_fresh_s
            else float('nan'))
        evidence = self._touchdown.update(
            float(message.timestamp) * 1e-6,
            float(message.z) if message.z_valid else float('nan'),
            float(message.vz), float(message.vx), float(message.vy),
            bool(message.v_z_valid and message.v_xy_valid),
            max(0.0, -float(self._command.linear.z)),
            marker_clearance)
        if evidence.confirmed:
            self.get_logger().warning(
                'SITL touchdown evidence confirmed: descent stalled for '
                f'{self._touchdown.config.confirm_s:.1f}s after '
                f'{evidence.progress_m:.3f} m measured descent',
                throttle_duration_sec=2.0)

    def _on_vehicle_status(self, message: VehicleStatus) -> None:
        self._nav_state = int(message.nav_state)

    def _on_land_detected(self, message: VehicleLandDetected) -> None:
        self._ground_contact = bool(
            message.ground_contact or message.maybe_landed)
        self._landed = bool(message.landed)
        if self._state in (LandingState.BLIND_FINAL_DESCENT,
                           LandingState.VISUAL_FINAL_DESCENT,
                           LandingState.PX4_LAND) and self._landed:
            self._complete()

    def _on_capture_clock(self, message: Clock) -> None:
        self._capture_clock.update(stamp_ns(message.clock), time.monotonic())

    def _on_pose(self, message: PoseStamped) -> None:
        if self._active_target_id != 0 or not uses_marker(self._state):
            return
        now = time.monotonic()
        capture_ns = stamp_ns(message.header.stamp)
        if self._capture_clock is not None:
            if not self._capture_clock.is_fresh(
                    capture_ns, now, self._marker_timeout):
                return
            if (self._last_capture_ns is not None
                    and capture_ns <= self._last_capture_ns):
                return
        if (self._secondary_topic
                and message.pose.position.z <= self._switch_distance):
            if (self._capture_clock is not None
                    and not self._capture_clock.is_fresh(
                        capture_ns, now, self._secondary_fresh_s)):
                return
            if (self._secondary_pose is None or not can_switch_to_secondary(
                    float(message.pose.position.z), self._switch_distance,
                    self._secondary_frames, self._secondary_required_frames,
                    now - self._secondary_pose_time, self._secondary_fresh_s)):
                self._command = Twist()
                self._approach_substate = 'waiting_for_id_1'
                return
            self._active_target_id = 1
            self._reset_controller()
            self._last_pose_time = float('-inf')
            self._last_capture_ns = None
            self._consecutive_pose_frames = 0
            self.get_logger().warning('Switching landing target from ID 0 to ID 1')
            self._process_pose(self._secondary_pose)
            return
        self._process_pose(message)

    def _on_secondary_pose(self, message: PoseStamped) -> None:
        if self._state is LandingState.VISUAL_FINAL_DESCENT:
            self._record_final_marker(message)
            return
        if not uses_marker(self._state):
            return
        now = time.monotonic()
        capture_ns = stamp_ns(message.header.stamp)
        if self._capture_clock is not None and not self._capture_clock.is_fresh(
                capture_ns, now, self._secondary_fresh_s):
            return
        if (self._secondary_pose is not None and
                capture_ns <= stamp_ns(self._secondary_pose.header.stamp)):
            return
        self._secondary_frames = (
            self._secondary_frames + 1
            if now - self._secondary_pose_time <= self._secondary_fresh_s else 1)
        self._secondary_pose = message
        self._secondary_pose_time = now
        if self._active_target_id == 1:
            self._process_pose(message)

    def _record_final_marker(self, message: PoseStamped) -> None:
        """Keep a fresh post-latch ID 1 range only as an airborne veto."""
        now = time.monotonic()
        if self._capture_clock is not None and not self._capture_clock.is_fresh(
                stamp_ns(message.header.stamp), now, self._secondary_fresh_s):
            return
        distance = float(message.pose.position.z)
        if not math.isfinite(distance) or distance <= 0.0:
            return
        self._final_marker_clearance = gripper_clearance_from_marker(
            distance, self._camera_to_gripper_vertical)
        self._final_marker_time = now

    def _process_pose(self, message: PoseStamped) -> None:
        if not uses_marker(self._state):
            return
        now = time.monotonic()
        capture_ns = stamp_ns(message.header.stamp)
        if self._capture_clock is not None:
            if not self._capture_clock.is_fresh(
                    capture_ns, now, self._marker_timeout):
                return
            if (self._last_capture_ns is not None
                    and capture_ns <= self._last_capture_ns):
                return
        camera_xyz = np.array([
            message.pose.position.x,
            message.pose.position.y,
            message.pose.position.z,
        ], dtype=np.float64)
        try:
            body = camera_target_to_body_flu(
                camera_xyz, self._rotation, self._camera_position)
            yaw_error = marker_yaw_error((
                message.pose.orientation.x, message.pose.orientation.y,
                message.pose.orientation.z, message.pose.orientation.w),
                self._rotation)
            self._marker_distance = max(0.0, float(camera_xyz[2]))
            self._gripper_clearance = gripper_clearance_from_marker(
                self._marker_distance, self._camera_to_gripper_vertical)
            self._approach_height = approach_height_m(
                self._gripper_clearance,
                self._dist_bottom,
                self._dist_bottom_valid)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=1.0)
            return

        if now - self._last_pose_time > self._marker_timeout:
            self._consecutive_pose_frames = 1
        else:
            self._consecutive_pose_frames += 1
        self._last_pose_time = now
        self._last_capture_ns = capture_ns
        self._horizontal_error = math.hypot(body[0], body[1])
        self._yaw_error = yaw_error

        if self._state in (LandingState.SEARCH, LandingState.LOCK):
            self._state = lock_state_from_frames(
                self._consecutive_pose_frames,
                self._lock_confirmation_frames)
            if self._state is not LandingState.VISUAL_APPROACH:
                self._command = Twist()
                self._approach_substate = ''
                return

        dt = 0.05 if self._last_pid_time is None else now - self._last_pid_time
        if dt <= 0.0 or dt > self._marker_timeout:
            self._forward_pid.reset()
            self._left_pid.reset()
            dt = 0.05
        self._last_pid_time = now

        forward_error = (
            0.0 if abs(body[0]) < self._deadband else float(body[0]))
        left_error = 0.0 if abs(body[1]) < self._deadband else float(body[1])
        command = Twist()
        command.linear.x = self._forward_pid.update(forward_error, dt)
        command.linear.y = self._left_pid.update(left_error, dt)
        command.angular.z = bounded_yaw_rate(
            yaw_error, self._yaw_kp, self._yaw_deadband,
            self._maximum_yaw_rate)
        if self._horizontal_error <= self._alignment_radius:
            descent_floor = (0.0 if self._visual_land_enabled
                             else self._blind_transition_agl)
            remaining = self._approach_height - descent_floor
            if remaining > 0.0:
                command.linear.z = -min(
                    self._secondary_maximum_descent
                    if self._active_target_id == 1 else self._maximum_descent,
                    self._vertical_kp * remaining)
            self._approach_substate = 'descending'
        else:
            self._approach_substate = 'aligning'
        self._command = command

        try:
            if self._visual_land_enabled:
                ready = (self._active_target_id == 1
                         and ready_for_visual_land(
                             self._marker_distance, self._horizontal_error,
                             yaw_error, self._visual_land_range,
                             self._blind_alignment_radius,
                             self._blind_yaw_tolerance))
            else:
                ready = ready_for_blind_descent(
                    self._approach_height,
                    self._horizontal_error,
                    self._blind_transition_agl,
                    self._blind_alignment_radius)
                ready = ready and abs(yaw_error) <= self._blind_yaw_tolerance
        except ValueError:
            ready = False
        if ready:
            self._blind_gate_frames += 1
        else:
            self._blind_gate_frames = 0

    def _request_latch(self) -> None:
        if self._latch_future is not None:
            return
        if not self._latch_client.service_is_ready():
            self._abort('latch service unavailable')
            return
        self._latch_future = self._latch_client.call_async(Trigger.Request())
        self._latch_started_at = time.monotonic()
        self.get_logger().warning(
            'Requesting XY/yaw latch for visual PX4 Land handoff'
            if self._visual_land_enabled else
            'Requesting XY/yaw latch for blind final descent')

    def _poll_latch(self, now: float) -> None:
        if self._state is not LandingState.VISUAL_APPROACH:
            return
        if (self._latch_future is None
                and self._blind_gate_frames >= self._blind_confirmation_frames):
            self._request_latch()
            return
        if self._latch_future is None:
            return
        if not self._latch_future.done():
            started = self._latch_started_at or now
            if now - started > self._latch_timeout:
                self._latch_future = None
                self._abort('latch service timeout')
            return
        try:
            result = self._latch_future.result()
        except Exception as error:  # noqa: BLE001 - service future
            self._latch_future = None
            self._abort(f'latch failed: {error}')
            return
        self._latch_future = None
        if result is None or not result.success:
            reason = 'latch rejected'
            if result is not None and result.message:
                reason = result.message
            self._abort(reason)
            return
        if self._visual_land_enabled:
            if (self._active_target_id != 1
                    or now - self._last_pose_time > self._secondary_fresh_s
                    or (self._capture_clock is not None
                        and not self._capture_clock.is_fresh(
                            self._last_capture_ns, now,
                            self._secondary_fresh_s))):
                self._abort('fresh ID 1 pose unavailable at Land handoff')
                return
            try:
                ready = ready_for_visual_land(
                    self._marker_distance, self._horizontal_error,
                    self._yaw_error, self._visual_land_range,
                    self._blind_alignment_radius,
                    self._blind_yaw_tolerance)
            except ValueError:
                ready = False
            if not ready:
                self._abort('ID 1 alignment lost at Land handoff')
                return
            self._state = LandingState.VISUAL_FINAL_DESCENT
            self._blind_started_at = now
            self._reset_controller()
            self._approach_substate = 'visual_final_descent'
            self._touchdown.start(
                self._gripper_clearance, self._secondary_maximum_descent)
            self.get_logger().warning(
                'Visual final descent: XY/yaw latched; PID Z descent '
                f'limited to {self._secondary_maximum_descent:.2f} m/s')
            return
        self._state = LandingState.BLIND_FINAL_DESCENT
        self._blind_started_at = now
        if self._land_handoff_enabled:
            if (self._local_z is None
                    or now - self._local_z_received_at > 0.5):
                self._abort('fresh local Z unavailable at blind transition')
                return
            self._blind_start_z = self._local_z
        self._reset_controller()
        self._approach_substate = ''
        self.get_logger().warning(
            'Blind final descent: XY/yaw latched, ArUco no longer required')

    def _abort(self, reason: str) -> None:
        if self._state in (LandingState.IDLE, LandingState.COMPLETE):
            return
        self._state = LandingState.ABORT
        self._abort_reason = reason
        self._latch_future = None
        self._land_future = None
        self._reset_controller()
        self.get_logger().warning(f'Landing ABORT: {reason}')

    def _complete(self) -> None:
        if self._state is LandingState.COMPLETE:
            return
        self._state = LandingState.COMPLETE
        self._land_future = None
        self._command = Twist()
        self._reset_controller()
        self.get_logger().warning(
            'Landing COMPLETE: PX4 reported landed')
        self._request_disarm_after_landed()

    def _request_disarm_after_landed(self) -> None:
        if self._disarm_requested or not self._landed:
            return
        if self._disarm_client.service_is_ready():
            self._disarm_requested = True
            self._call_trigger(self._disarm_client)
        else:
            self.get_logger().error(
                'PX4 landed but request_disarm is unavailable; will retry',
                throttle_duration_sec=1.0)

    def _request_px4_land(self, now: float, reason: str) -> None:
        if not self._land_client.service_is_ready():
            self._abort('PX4 Land service unavailable')
            return
        self._land_future = self._land_client.call_async(Trigger.Request())
        self._land_requested_at = now
        self._land_request_reason = reason
        self._command = Twist()
        self.get_logger().warning(f'Requesting PX4 Land: {reason}')

    def _poll_px4_land(self, now: float) -> None:
        if self._state not in (LandingState.BLIND_FINAL_DESCENT,
                               LandingState.VISUAL_FINAL_DESCENT,
                               LandingState.PX4_LAND):
            return
        if self._land_future is not None:
            if not self._land_future.done():
                if now - self._land_requested_at > self._latch_timeout:
                    self._abort('PX4 Land service timeout')
                return
            try:
                result = self._land_future.result()
            except Exception as error:  # noqa: BLE001 - service future
                self._abort(f'PX4 Land service failed: {error}')
                return
            self._land_future = None
            if result is None or not result.success:
                self._abort('PX4 Land request rejected by bridge')
                return
            self._state = LandingState.PX4_LAND
            self._approach_substate = 'waiting_for_px4_land'
        if self._state is LandingState.PX4_LAND:
            elapsed = now - self._land_requested_at
            if self._nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self._approach_substate = 'px4_land_active'
            elif elapsed > self._land_mode_timeout:
                self._abort('PX4 did not enter Land mode')
            if elapsed > self._landed_timeout and not self._landed:
                self._abort('PX4 Land timed out without landed')

    def _publish(self) -> None:
        if not publishes_command(self._state):
            return
        now = time.monotonic()
        if uses_marker(self._state):
            fresh = now - self._last_pose_time <= self._marker_timeout
            if self._capture_clock is not None:
                fresh = fresh and self._capture_clock.is_fresh(
                    self._last_capture_ns, now, self._marker_timeout)
            if not fresh:
                next_state = on_marker_stale(self._state)
                if next_state is LandingState.ABORT:
                    self._abort(
                        'ID 1 lost before visual Land handoff'
                        if self._visual_land_enabled and self._active_target_id == 1
                        else 'marker lost before blind transition')
                elif next_state is LandingState.SEARCH:
                    self._state = LandingState.SEARCH
                    self._consecutive_pose_frames = 0
                    self._blind_gate_frames = 0
                    self._reset_controller()
                else:
                    self._command = Twist()
            elif (self._visual_land_enabled
                  and self._active_target_id == 1
                  and (now - self._last_pose_time > self._secondary_fresh_s
                       or (self._capture_clock is not None
                           and not self._capture_clock.is_fresh(
                               self._last_capture_ns, now,
                               self._secondary_fresh_s)))):
                self._command = Twist()
                self._blind_gate_frames = 0
                self._last_pid_time = None
                self._approach_substate = 'waiting_for_fresh_id_1'

        self._poll_latch(now)

        if self._state is LandingState.VISUAL_FINAL_DESCENT:
            command = Twist()
            started = self._blind_started_at or now
            if self._land_future is None:
                if self._ground_contact:
                    self._request_px4_land(now, 'PX4 ground_contact')
                elif self._touchdown.last.confirmed:
                    self._request_px4_land(
                        now, 'SITL stalled-descent touchdown evidence')
                elif now - started > self._final_descent_timeout:
                    self._abort(
                        'visual final descent timeout without touchdown '
                        'evidence; holding latched XY/yaw')
                else:
                    command.linear.z = -self._secondary_maximum_descent
            if self._state is LandingState.VISUAL_FINAL_DESCENT:
                self._command = command

        if self._state is LandingState.BLIND_FINAL_DESCENT:
            command = Twist()
            if self._land_future is None:
                speed = (
                    self._touchdown_descent_speed
                    if self._ground_contact else self._blind_descent_speed)
                command.linear.z = -speed
            self._command = command
            started = self._blind_started_at or now
            if (self._land_handoff_enabled and self._land_future is None
                    and self._blind_start_z is not None
                    and self._local_z is not None
                    and now - self._local_z_received_at <= 0.5
                    and ready_for_land_handoff(
                        self._blind_start_z, self._local_z,
                        self._land_handoff_descent, now - started,
                        self._land_handoff_min_duration)):
                self._request_px4_land(now, 'measured blind descent')
            elif (self._land_future is None
                  and now - started > self._maximum_blind_duration):
                self._abort(
                    'blind descent timeout; holding latched XY/yaw')
            elif self._landed:
                self._complete()

        if (self._land_future is not None
                or self._state is LandingState.PX4_LAND):
            self._command = Twist()
            self._poll_px4_land(now)

        if self._state in (LandingState.ABORT, LandingState.COMPLETE):
            self._command = Twist()
        if self._state is LandingState.COMPLETE:
            self._request_disarm_after_landed()

        self._commands.publish(self._command)
        state = String()
        state.data = self._state.value
        self._state_pub.publish(state)

    def _publish_status(self) -> None:
        status = DiagnosticStatus()
        status.name = 'aruco_landing_pid'
        status.hardware_id = 'down_camera'
        if self._state is LandingState.IDLE:
            status.level = DiagnosticStatus.STALE
        elif self._state in (LandingState.ABORT,):
            status.level = DiagnosticStatus.ERROR
        elif self._state in (
                LandingState.SEARCH, LandingState.LOCK,
                LandingState.COMPLETE):
            status.level = DiagnosticStatus.WARN
        else:
            status.level = DiagnosticStatus.OK
        status.message = self._state.value
        status.values = [
            KeyValue(key='enabled', value=str(self._enabled).lower()),
            KeyValue(key='state', value=self._state.value),
            KeyValue(key='active_target_id', value=str(self._active_target_id)),
            KeyValue(key='approach_substate', value=self._approach_substate),
            KeyValue(key='abort_reason', value=self._abort_reason),
            KeyValue(key='horizontal_error_m',
                     value=f'{self._horizontal_error:.3f}'),
            KeyValue(key='yaw_error_rad',
                     value=f'{self._yaw_error:.3f}'),
            KeyValue(key='marker_distance_m',
                     value=f'{self._marker_distance:.3f}'),
            KeyValue(key='gripper_clearance_m',
                     value=f'{self._gripper_clearance:.3f}'),
            KeyValue(key='approach_height_m',
                     value=f'{self._approach_height:.3f}'),
            KeyValue(key='dist_bottom_valid',
                     value=str(self._dist_bottom_valid).lower()),
            KeyValue(key='dist_bottom_m',
                     value=f'{self._dist_bottom:.3f}'),
            KeyValue(key='lock_frames',
                     value=str(self._consecutive_pose_frames)),
            KeyValue(key='blind_gate_frames',
                     value=str(self._blind_gate_frames)),
            KeyValue(key='landed', value=str(self._landed).lower()),
            KeyValue(key='ground_contact',
                     value=str(self._ground_contact).lower()),
            KeyValue(key='px4_nav_state', value=str(self._nav_state)),
            KeyValue(key='touchdown_reason',
                     value=self._touchdown.last.reason),
            KeyValue(key='touchdown_progress_m',
                     value=f'{self._touchdown.last.progress_m:.3f}'),
            KeyValue(key='touchdown_window_progress_m',
                     value=f'{self._touchdown.last.window_progress_m:.3f}'),
            KeyValue(key='land_request_reason',
                     value=self._land_request_reason),
            KeyValue(key='blind_descent_progress_m', value=(
                f'{self._local_z - self._blind_start_z:.3f}'
                if self._local_z is not None and self._blind_start_z is not None
                else 'nan')),
            KeyValue(
                key='camera_position_body_flu_m',
                value=','.join(
                    f'{value:.3f}' for value in self._camera_position)),
        ]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._status.publish(array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArucoLandingPidNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
