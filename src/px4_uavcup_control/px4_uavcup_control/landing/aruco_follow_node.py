#!/usr/bin/env python3
"""Opt-in follower and lander for a moving ArUco target.

It publishes body-FLU cmd_vel only. Landing is a separate explicit request;
disarming goes through the adapter services, never directly to PX4.
"""

from __future__ import annotations

import math

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from px4_msgs.msg import (
    VehicleAttitude,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .capture_clock import CaptureClock, stamp_ns
from .follow import (
    FollowController,
    FollowState,
    History,
    LandingConfig,
    LandingPhase,
    LandingSequence,
    heading_from_quaternion_wxyz,
    ned_velocity_to_body_flu,
    next_follow_state,
    offset_marker_point,
    target_ned,
)
from .pid import DOWN_CAMERA_OPTICAL_TO_BODY_FLU, bounded_yaw_rate, marker_yaw_error
from .target_estimator import TargetTracker


class ArucoFollowNode(Node):
    """Keep the vehicle above a moving target at constant height."""

    def __init__(self) -> None:
        super().__init__('aruco_follow')
        defaults = {
            'enabled': False,
            'target_pose_topic': '/uav/aruco/target_pose',
            'secondary_pose_topic': '/uav/aruco/secondary_pose',
            'cmd_vel_topic': '/aruco_land/cmd_vel',
            'local_position_topic': '/fmu/out/vehicle_local_position_v1',
            'attitude_topic': '/fmu/out/vehicle_attitude',
            'vehicle_status_topic': '/fmu/out/vehicle_status_v1',
            'capture_clock_topic': '',
            'publish_rate_hz': 20.0,
            'filter_model': 'cv',
            'filter_accel_std_m_s2': 2.0,
            'filter_yaw_accel_std_rad_s2': 2.0,
            'measurement_std_m': 0.02,
            'measurement_std_per_m': 0.02,
            'confirmation_frames': 3,
            'fresh_timeout_s': 0.3,
            'max_coast_s': 1.5,
            'max_position_std_m': 0.6,
            'kp': 1.5,
            'ki': 0.1,
            'kd': 0.3,
            'integral_limit_m_s': 0.4,
            'max_speed_m_s': 2.5,
            # Feed forward the velocity this far ahead to offset the PX4
            # velocity-loop lag; only the turn model changes it with time.
            'feedforward_lead_s': 0.3,
            'yaw_kp_rad_s_per_rad': 2.5,
            'maximum_yaw_rate_rad_s': 1.0,
            'yaw_deadband_rad': 0.04,
            'search_height_m': 3.0,
            # A lost target keeps moving: follow the prediction this long
            # while climbing for a wider view.
            'reacquire_dead_reckon_s': 3.0,
            'search_climb_speed_m_s': 0.6,
            'vehicle_state_timeout_s': 0.5,
            'camera_to_body_flu_rotation':
                DOWN_CAMERA_OPTICAL_TO_BODY_FLU.reshape(-1).tolist(),
            'camera_position_body_flu_m': [0.0, 0.0, 0.0],
            # ID 1 centre expressed in the ID 0 marker frame.
            'primary_to_target_marker_m': [0.215, 0.0, 0.0485],
            'land_detected_topic': '/fmu/out/vehicle_land_detected',
            'disarm_service': '/cmd_vel_to_px4/request_disarm',
            'force_disarm_service':
                '/cmd_vel_to_px4/request_force_disarm',
            'disarm_timeout_s': 3.0,
        }
        landing = LandingConfig()
        for name, value in vars(landing).items():
            defaults[f'landing_{name}'] = value
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def value(name):
            return self.get_parameter(name).value

        self._rotation = np.asarray(
            value('camera_to_body_flu_rotation'), dtype=np.float64).reshape(3, 3)
        self._camera_position = np.asarray(
            value('camera_position_body_flu_m'), dtype=np.float64)
        self._offset = np.asarray(
            value('primary_to_target_marker_m'), dtype=np.float64)
        self._std = float(value('measurement_std_m'))
        self._std_per_m = float(value('measurement_std_per_m'))
        self._confirm = int(value('confirmation_frames'))
        self._fresh = float(value('fresh_timeout_s'))
        self._max_coast = float(value('max_coast_s'))
        self._max_std = float(value('max_position_std_m'))
        self._yaw_kp = float(value('yaw_kp_rad_s_per_rad'))
        self._max_yaw_rate = float(value('maximum_yaw_rate_rad_s'))
        self._yaw_deadband = float(value('yaw_deadband_rad'))
        self._search_height = float(value('search_height_m'))
        self._climb_speed = float(value('search_climb_speed_m_s'))
        self._state_timeout = float(value('vehicle_state_timeout_s'))
        self._lead = float(value('feedforward_lead_s'))
        self._reckon_s = float(value('reacquire_dead_reckon_s'))
        self._lost_ns = None
        rate = float(value('publish_rate_hz'))
        if not (rate > 0 and self._std > 0 and self._std_per_m >= 0
                and self._confirm > 0 and 0 < self._fresh < self._max_coast
                and self._max_std > 0 and self._search_height > 0
                and self._climb_speed > 0 and self._state_timeout > 0
                and 0 <= self._lead <= 1.0):
            raise ValueError('follow parameters are out of range')

        self._tracker = TargetTracker(
            model=str(value('filter_model')),
            accel_std=float(value('filter_accel_std_m_s2')),
            yaw_accel_std=float(value('filter_yaw_accel_std_rad_s2')))
        self._controller = FollowController(
            float(value('kp')), float(value('ki')), float(value('kd')),
            float(value('integral_limit_m_s')), float(value('max_speed_m_s')))

        self._landing = LandingSequence(LandingConfig(**{
            name: float(value(f'landing_{name}'))
            for name in vars(landing)}))
        self._disarm_timeout = float(value('disarm_timeout_s'))
        self._arming_state = None
        self._ground_contact = False
        self._landed = False
        self._positions = History()
        self._attitudes = History()
        self._position = None
        self._attitude = None
        self._position_ns = None
        self._attitude_ns = None
        self._xy_reset_counter = None
        self._nav_state = None
        self._enabled = bool(value('enabled'))
        self._state = FollowState.IDLE
        self._reset_tracking()

        clock_topic = str(value('capture_clock_topic'))
        self._capture_clock = CaptureClock() if clock_topic else None
        self._clock_ns = None
        if clock_topic:
            self.create_subscription(Clock, clock_topic, self._on_clock, 10)

        self._commands = self.create_publisher(
            Twist, str(value('cmd_vel_topic')), 10)
        self._status = self.create_publisher(
            DiagnosticArray, '/uav/aruco/follow_status', 10)
        self._estimate_pub = self.create_publisher(
            Odometry, '/uav/aruco/target_estimate', 10)
        self.create_subscription(
            PoseStamped, str(value('target_pose_topic')),
            lambda msg: self._on_marker(msg, primary=True), 10)
        self.create_subscription(
            PoseStamped, str(value('secondary_pose_topic')),
            lambda msg: self._on_marker(msg, primary=False), 10)
        px4_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            VehicleLocalPosition, str(value('local_position_topic')),
            self._on_local_position, px4_qos)
        self.create_subscription(
            VehicleAttitude, str(value('attitude_topic')),
            self._on_attitude, px4_qos)
        self.create_subscription(
            VehicleStatus, str(value('vehicle_status_topic')),
            self._on_status, px4_qos)
        self.create_subscription(
            VehicleLandDetected, str(value('land_detected_topic')),
            self._on_land_detected, px4_qos)
        self._state_pub = self.create_publisher(
            String, '/uav/aruco/follow_state', 10)
        self._measurement_pub = self.create_publisher(
            PoseStamped, '/uav/aruco/target_measurement', 10)
        self._disarm_client = self.create_client(
            Trigger, str(value('disarm_service')))
        self._force_disarm_client = self.create_client(
            Trigger, str(value('force_disarm_service')))
        self.create_service(SetBool, '~/enable', self._on_enable)
        self.create_service(Trigger, '~/start_landing', self._on_start_landing)
        self.create_service(Trigger, '~/start_following', self._on_start)
        self.create_service(Trigger, '~/abort', self._on_abort)
        self._last_tick_ns = None
        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(0.2, self._publish_status)
        self.get_logger().warning(
            f'ArUco follower enabled={self._enabled} filter={self._tracker.model}; '
            'it only publishes cmd_vel and never arms or changes PX4 mode')

    # Time: camera stamps and vehicle history share one clock.
    def _now_ns(self):
        if self._capture_clock is not None:
            return self._clock_ns
        return self.get_clock().now().nanoseconds

    def _on_clock(self, message: Clock) -> None:
        now_ns = stamp_ns(message.clock)
        if self._clock_ns is not None and now_ns < self._clock_ns:
            self._positions.clear()
            self._attitudes.clear()
            self._stop('simulation clock reset')
        self._clock_ns = now_ns

    def _on_local_position(self, message: VehicleLocalPosition) -> None:
        now_ns = self._now_ns()
        if now_ns is None or not (message.xy_valid and message.z_valid
                                  and message.v_xy_valid):
            return
        counter = int(message.xy_reset_counter)
        if self._xy_reset_counter is not None and counter != self._xy_reset_counter:
            # Stored target and vehicle positions are in the old origin.
            self._positions.clear()
            self._tracker.reset()
            self._frames = 0
        self._xy_reset_counter = counter
        self._position = np.array(
            [message.x, message.y, message.z,
             message.vx, message.vy, message.vz], dtype=np.float64)
        self._position_ns = now_ns
        self._positions.push(now_ns, self._position)

    def _on_attitude(self, message: VehicleAttitude) -> None:
        now_ns = self._now_ns()
        if now_ns is None:
            return
        q = np.array(message.q, dtype=np.float64)
        if self._attitude is not None and float(q @ self._attitude) < 0:
            q = -q
        self._attitude = q
        self._attitude_ns = now_ns
        self._attitudes.push(now_ns, q)

    def _on_status(self, message: VehicleStatus) -> None:
        self._nav_state = int(message.nav_state)
        self._arming_state = int(message.arming_state)

    def _on_land_detected(self, message: VehicleLandDetected) -> None:
        self._ground_contact = bool(
            message.ground_contact or message.maybe_landed)
        self._landed = bool(message.landed)

    def _on_start_landing(self, request, response):
        del request
        if self._state not in (FollowState.TRACKING, FollowState.COASTING):
            response.success = False
            response.message = (
                f'landing needs a tracked target; state={self._state.value}')
            return response
        self._landing.reset()
        self._landing_requested = True
        response.success = True
        response.message = 'landing requested: descend while aligned'
        self.get_logger().warning(response.message)
        return response

    def _on_marker(self, message: PoseStamped, primary: bool) -> None:
        if self._state is FollowState.IDLE:
            return
        capture_ns = stamp_ns(message.header.stamp)
        now_ns = self._now_ns()
        if now_ns is None or not 0 <= now_ns - capture_ns <= self._fresh * 1e9:
            return
        vehicle = self._positions.lookup(capture_ns)
        attitude = self._attitudes.lookup(capture_ns)
        if vehicle is None or attitude is None:
            return
        pose = message.pose
        camera = np.array([pose.position.x, pose.position.y, pose.position.z])
        quaternion = (pose.orientation.x, pose.orientation.y,
                      pose.orientation.z, pose.orientation.w)
        try:
            yaw_error = marker_yaw_error(quaternion, self._rotation)
            if primary:
                camera = offset_marker_point(camera, quaternion, self._offset)
            target = target_ned(camera, self._rotation, self._camera_position,
                                attitude, vehicle[:3])
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=1.0)
            return
        std = self._std + self._std_per_m * float(np.linalg.norm(camera))
        if not self._tracker.update(capture_ns * 1e-9, target[:2], std):
            return
        if self._last_measurement_ns is None or (
                capture_ns - self._last_measurement_ns > self._fresh * 1e9):
            self._frames = 0
        self._frames += 1
        self._last_measurement_ns = capture_ns
        self._yaw_error = yaw_error
        # The deck height is constant, so smooth it heavily.
        self._target_down = float(
            target[2] if not math.isfinite(self._target_down)
            else self._target_down + 0.2 * (target[2] - self._target_down))
        measurement = PoseStamped()
        measurement.header.stamp = message.header.stamp
        measurement.header.frame_id = 'px4_local_ned'
        measurement.pose.position.x = float(target[0])
        measurement.pose.position.y = float(target[1])
        measurement.pose.position.z = float(target[2])
        # Marker ID in orientation.x for offline replay.
        measurement.pose.orientation.x = 0.0 if primary else 1.0
        measurement.pose.orientation.w = std
        self._measurement_pub.publish(measurement)

    def _reset_tracking(self) -> None:
        self._tracker.reset()
        self._controller.reset()
        self._frames = 0
        self._last_measurement_ns = None
        self._yaw_error = 0.0
        self._target_down = float('nan')
        self._estimate = None
        self._horizontal_error = float('nan')
        self._command = Twist()
        self._landing_requested = False
        self._landing.reset()
        self._disarm_future = None
        self._touchdown_ns = None

    def _stop(self, reason: str) -> None:
        if self._state is FollowState.IDLE:
            return
        self._state = FollowState.IDLE
        self._reset_tracking()
        self._commands.publish(Twist())
        self.get_logger().warning(f'Following stopped: {reason}')

    def _on_enable(self, request, response):
        if not request.data:
            self._stop('disabled')
        self._enabled = bool(request.data)
        response.success = True
        response.message = (
            'follower enabled; call start_following' if self._enabled
            else 'follower disabled')
        self.get_logger().warning(response.message)
        return response

    def _on_start(self, request, response):
        del request
        if not self._enabled or self._state is not FollowState.IDLE:
            response.success = False
            response.message = (
                'follower is disabled; enable it first' if not self._enabled
                else f'already active in state {self._state.value}')
            return response
        self._reset_tracking()
        self._state = FollowState.SEARCH
        response.success = True
        response.message = 'following started: SEARCH; PX4 mode is unchanged'
        self.get_logger().warning(response.message)
        return response

    def _on_abort(self, request, response):
        del request
        self._stop('operator abort')
        response.success = True
        response.message = 'follower idle'
        return response

    def _vehicle_state_fresh(self, now_ns) -> bool:
        limit = self._state_timeout * 1e9
        return (self._position_ns is not None and self._attitude_ns is not None
                and now_ns - self._position_ns <= limit
                and now_ns - self._attitude_ns <= limit)

    def _tick(self) -> None:
        now_ns = self._now_ns()
        if self._state is FollowState.IDLE or now_ns is None:
            return
        previous_ns, self._last_tick_ns = self._last_tick_ns, now_ns
        dt = 0.0 if previous_ns is None else (now_ns - previous_ns) * 1e-9
        if not 0.0 <= dt <= 0.5:
            dt = 0.0
        command = Twist()
        if (self._landing.phase is LandingPhase.TOUCHDOWN
                and self._state is not FollowState.LANDED):
            if self._arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                self.get_logger().warning('Landed on the deck and disarmed')
                self._state = FollowState.LANDED
            elif now_ns - self._touchdown_ns > self._disarm_timeout * 1e9:
                self._stop('disarm not accepted after touchdown')
                return
        if self._state is FollowState.LANDED:
            self._commands.publish(command)
            self._publish_state()
            return
        if not self._vehicle_state_fresh(now_ns):
            self._commands.publish(command)
            return

        estimate = self._tracker.estimate(now_ns * 1e-9)
        age = math.inf if estimate is None else estimate.age_s
        std = math.inf if estimate is None else estimate.position_std_m
        committed = self._landing.phase is not LandingPhase.APPROACH
        if self._state is FollowState.LANDED:
            state = self._state
        elif committed:
            # Close to the deck the marker leaves the image: stay on the
            # prediction, bounded by the commit and disarm timeouts.
            state = self._state
        else:
            state = next_follow_state(
                self._state, self._frames >= self._confirm, age, std,
                self._fresh, self._max_coast, self._max_std)
        if state is not self._state:
            self.get_logger().warning(
                f'Follow {self._state.value} -> {state.value}')
            if state is FollowState.REACQUIRE:
                # Keep the filter: its prediction (which turns with the
                # target in the turn model) is where to look first.
                self._lost_ns = now_ns
                self._frames = 0
                self._landing.reset()
            self._state = state

        if (self._state in (FollowState.TRACKING, FollowState.COASTING)
                and estimate is not None):
            error = estimate.position - self._position[:2]
            feedforward = self._tracker.estimate(
                now_ns * 1e-9 + self._lead).velocity
            velocity = self._controller.update(
                error, feedforward, self._position[3:5], dt,
                integrate=self._nav_state
                == VehicleStatus.NAVIGATION_STATE_OFFBOARD)
            self._horizontal_error = float(np.linalg.norm(error))
            if self._landing_requested:
                command.linear.z = self._landing_step(estimate, now_ns)
                if self._landing.phase is LandingPhase.TOUCHDOWN:
                    # On the deck: ride with it, no position correction.
                    velocity = estimate.velocity
            self._set_horizontal(command, velocity)
            if (self._state is FollowState.TRACKING
                    and self._landing.phase is LandingPhase.APPROACH):
                command.angular.z = bounded_yaw_rate(
                    self._yaw_error, self._yaw_kp, self._yaw_deadband,
                    self._max_yaw_rate)
        elif self._state is FollowState.REACQUIRE:
            if -self._position[2] < self._search_height:
                command.linear.z = self._climb_speed
            if (estimate is not None and self._lost_ns is not None
                    and now_ns - self._lost_ns <= self._reckon_s * 1e9):
                self._set_horizontal(command, self._controller.update(
                    estimate.position - self._position[:2],
                    estimate.velocity, self._position[3:5], dt,
                    integrate=False))
            elif self._tracker.initialized and (
                    now_ns - self._lost_ns > self._reckon_s * 1e9):
                self._tracker.reset()
                self._target_down = float('nan')
                estimate = None

        self._estimate = estimate
        self._command = command
        self._commands.publish(command)
        self._publish_state()
        if estimate is not None:
            self._publish_estimate(estimate, now_ns)

    def _publish_state(self) -> None:
        message = String()
        message.data = (
            self._landing.phase.value
            if self._landing_requested and self._state in (
                FollowState.TRACKING, FollowState.COASTING)
            else self._state.value)
        self._state_pub.publish(message)

    def _set_horizontal(self, command, velocity_ne) -> None:
        heading = heading_from_quaternion_wxyz(self._attitude)
        command.linear.x, command.linear.y = map(
            float, ned_velocity_to_body_flu(*velocity_ne, heading))

    def _landing_step(self, estimate, now_ns) -> float:
        previous = self._landing.phase
        up = self._landing.update(
            now_ns * 1e-9,
            self._target_down - self._position[2],
            self._horizontal_error,
            float(np.linalg.norm(self._position[3:5] - estimate.velocity)),
            float(self._position[5]),
            self._state is FollowState.TRACKING,
            self._ground_contact, self._landed)
        phase = self._landing.phase
        if phase is not previous:
            self.get_logger().warning(
                f'Landing {previous.value} -> {phase.value}: '
                f'height={self._target_down - self._position[2]:.2f} m '
                f'error={self._horizontal_error:.3f} m')
        if phase is LandingPhase.TOUCHDOWN:
            self._disarm(now_ns)
        return up

    def _disarm(self, now_ns) -> None:
        if self._touchdown_ns is None:
            self._touchdown_ns = now_ns
        if self._disarm_future is not None and not self._disarm_future.done():
            return
        # PX4 landed=true allows the normal request. On a moving deck only a
        # profile that enables force disarm in the adapter will accept it.
        client = (self._disarm_client if self._landed
                  else self._force_disarm_client)
        if client.service_is_ready():
            self._disarm_future = client.call_async(Trigger.Request())

    def _publish_estimate(self, estimate, now_ns) -> None:
        message = Odometry()
        message.header.stamp.sec = int(now_ns // 1_000_000_000)
        message.header.stamp.nanosec = int(now_ns % 1_000_000_000)
        message.header.frame_id = 'px4_local_ned'
        position = message.pose.pose.position
        position.x, position.y = map(float, estimate.position)
        position.z = self._target_down
        linear = message.twist.twist.linear
        linear.x, linear.y = map(float, estimate.velocity)
        self._estimate_pub.publish(message)

    def _publish_status(self) -> None:
        status = DiagnosticStatus()
        status.name = 'aruco_follow'
        status.hardware_id = 'down_camera'
        status.level = (DiagnosticStatus.STALE
                        if self._state is FollowState.IDLE
                        else DiagnosticStatus.OK
                        if self._state is FollowState.TRACKING
                        else DiagnosticStatus.WARN)
        status.message = self._state.value
        estimate = self._estimate
        values = {
            'enabled': str(self._enabled).lower(),
            'state': self._state.value,
            'filter': self._tracker.model,
            'age_s': f'{estimate.age_s:.3f}' if estimate else 'nan',
            'position_std_m':
                f'{estimate.position_std_m:.3f}' if estimate else 'nan',
            'velocity_north_m_s':
                f'{estimate.velocity[0]:.3f}' if estimate else 'nan',
            'velocity_east_m_s':
                f'{estimate.velocity[1]:.3f}' if estimate else 'nan',
            'horizontal_error_m': f'{self._horizontal_error:.3f}',
            'height_above_target_m': (
                f'{self._target_down - self._position[2]:.3f}'
                if self._position is not None else 'nan'),
            'px4_nav_state': str(self._nav_state),
            'landing_requested': str(self._landing_requested).lower(),
            'landing_phase': self._landing.phase.value,
            'landing_aborts': str(self._landing.aborts),
        }
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._status.publish(array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArucoFollowNode()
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
