#!/usr/bin/env python3
"""Adapt body-FLU ``/cmd_vel`` commands to PX4 Offboard trajectory setpoints.

The landing/control stack publishes ``geometry_msgs/Twist`` in body FLU. PX4
expects trajectory velocities in the earth-fixed NED frame. This node rotates
and converts horizontal velocity, holds altitude, and limits acceleration.

Safety policy:

* disabled by default;
* never arms the vehicle or requests Offboard mode;
* stops horizontal/yaw motion when ``/cmd_vel`` times out;
* continues holding altitude after a command timeout while enabled.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleCommandAck,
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
from std_srvs.srv import SetBool, Trigger


def clamp_xy(vx: float, vy: float, maximum: float) -> Tuple[float, float]:
    """Limit a 2D vector by magnitude without changing its direction."""
    if maximum < 0.0:
        raise ValueError('maximum must be non-negative')
    magnitude = math.hypot(vx, vy)
    if magnitude <= maximum or magnitude == 0.0:
        return vx, vy
    scale = maximum / magnitude
    return vx * scale, vy * scale


def slew_xy(
    current_x: float,
    current_y: float,
    target_x: float,
    target_y: float,
    max_delta: float,
) -> Tuple[float, float]:
    """Move a 2D command toward its target by at most ``max_delta``."""
    if max_delta < 0.0:
        raise ValueError('max_delta must be non-negative')
    delta_x = target_x - current_x
    delta_y = target_y - current_y
    delta_norm = math.hypot(delta_x, delta_y)
    if delta_norm <= max_delta or delta_norm == 0.0:
        return target_x, target_y
    scale = max_delta / delta_norm
    return current_x + delta_x * scale, current_y + delta_y * scale


def body_flu_to_ned_velocity(
    forward: float,
    left: float,
    heading_ned: float,
) -> Tuple[float, float]:
    """Rotate ROS body FLU horizontal velocity into PX4 earth NED."""
    cos_heading = math.cos(heading_ned)
    sin_heading = math.sin(heading_ned)
    velocity_north = cos_heading * forward + sin_heading * left
    velocity_east = sin_heading * forward - cos_heading * left
    return velocity_north, velocity_east


def ros_yaw_rate_to_ned(yaw_rate_enu: float) -> float:
    """ROS positive CCW/up becomes PX4 NED positive clockwise/down."""
    return -yaw_rate_enu


PX4_FORCE_ARM_DISARM_MAGIC = 21196.0


def force_disarm_allowed(profile_allows: bool, enabled: bool) -> bool:
    return bool(profile_allows and enabled)


def land_request_allowed(enabled: bool, latched: bool, armed: bool,
                         nav_state: int, position_valid: bool) -> bool:
    """Gate PX4 Land on a currently controlled, armed Offboard descent."""
    return (enabled and latched and armed and position_valid
            and nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)


def offboard_setpoints_allowed(nav_state: Optional[int]) -> bool:
    """Stop Offboard setpoints once PX4 runs AUTO_LAND.

    /fmu/in/trajectory_setpoint is the same uORB topic that PX4 Land writes.
    Interleaving the adapter hold setpoint with Land's descent setpoint makes
    MulticopterLandDetector toggle in_descend/low_throttle, so landed never
    triggers (SITL bag landing_20261206_215633).
    """
    return nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND


def integrate_altitude_target(
    target_z_ned: float,
    velocity_up: float,
    dt: float,
    minimum_altitude: float,
    maximum_altitude: float,
) -> float:
    """Integrate ROS up velocity into a bounded PX4 NED Z target."""
    if dt <= 0.0 or minimum_altitude <= 0.0:
        raise ValueError('dt and minimum altitude must be positive')
    if maximum_altitude <= minimum_altitude:
        raise ValueError('maximum altitude must exceed minimum altitude')
    values = (target_z_ned, velocity_up, dt,
              minimum_altitude, maximum_altitude)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('altitude integration inputs must be finite')
    updated = target_z_ned - velocity_up * dt
    return max(-maximum_altitude, min(-minimum_altitude, updated))


def px4_quaternion_to_heading_ned(q_wxyz) -> float:
    """Extract PX4 NED heading from a FRD-body-to-NED quaternion."""
    w, x, y, z = (float(value) for value in q_wxyz)
    norm_sq = w * w + x * x + y * y + z * z
    if not math.isfinite(norm_sq) or norm_sq == 0.0:
        raise ValueError('PX4 attitude quaternion is invalid')
    return math.atan2(
        2.0 * (w * z + x * y) / norm_sq,
        1.0 - 2.0 * (y * y + z * z) / norm_sq,
    )


def vehicle_command_result_text(result: int) -> str:
    """Return a readable MAVLink/PX4 vehicle-command result."""
    names = {
        VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED: 'ACCEPTED',
        VehicleCommandAck.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
            'TEMPORARILY_REJECTED',
        VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED: 'DENIED',
        VehicleCommandAck.VEHICLE_CMD_RESULT_UNSUPPORTED: 'UNSUPPORTED',
        VehicleCommandAck.VEHICLE_CMD_RESULT_FAILED: 'FAILED',
        VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS: 'IN_PROGRESS',
        VehicleCommandAck.VEHICLE_CMD_RESULT_CANCELLED: 'CANCELLED',
    }
    return names.get(int(result), f'UNKNOWN({int(result)})')


def initial_target_z_ned(
    current_z_ned: float,
    configured_altitude_m: float,
    hold_current_altitude: bool,
) -> float:
    """Select a safe initial NED Z target when the adapter is enabled."""
    if hold_current_altitude:
        return float(current_z_ned)
    return -float(configured_altitude_m)


def ros_up_to_ned_down(velocity_up: float) -> float:
    """ROS body-up velocity becomes PX4 NED-down velocity."""
    if not math.isfinite(velocity_up):
        raise ValueError('vertical velocity must be finite')
    return -float(velocity_up)


def latched_position_velocity(
    north: float,
    east: float,
    yaw_ned: float,
    velocity_up: float,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], float]:
    """Mixed PX4 setpoint: hold N/E/yaw, descend with NED-down velocity.

    ``TrajectorySetpoint`` NaNs select the controller per axis. Non-NaN
    position on an axis is tracked as position; a NaN position with a finite
    velocity on that axis is tracked as velocity. This is the PX4 v1.17
    multicopter combination used for the blind final descent.
    """
    values = (north, east, yaw_ned, velocity_up)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('latched setpoint values must be finite')
    nan = float('nan')
    return (
        (float(north), float(east), nan),
        (nan, nan, ros_up_to_ned_down(velocity_up)),
        float(yaw_ned),
    )


class CmdVelToPx4(Node):
    """Safe, explicitly-enabled velocity adapter for PX4 Offboard mode."""

    def __init__(self) -> None:
        super().__init__('cmd_vel_to_px4')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter(
            'local_position_topic', '/fmu/out/vehicle_local_position_v1')
        self.declare_parameter(
            'attitude_topic', '/fmu/out/vehicle_attitude')
        self.declare_parameter(
            'vehicle_status_topic', '/fmu/out/vehicle_status_v1')
        self.declare_parameter(
            'land_detected_topic', '/fmu/out/vehicle_land_detected')
        self.declare_parameter('target_altitude_m', 0.7)
        self.declare_parameter('hold_current_altitude_on_enable', True)
        self.declare_parameter('max_xy_speed_m_s', 0.4)
        self.declare_parameter('max_yaw_rate_rad_s', 0.3)
        self.declare_parameter('max_xy_accel_m_s2', 0.3)
        self.declare_parameter('max_yaw_accel_rad_s2', 0.5)
        self.declare_parameter('allow_vertical_cmd_vel', False)
        # Simulation only: PX4 does not report landed on a moving deck.
        self.declare_parameter('allow_force_disarm', False)
        self.declare_parameter('minimum_target_altitude_m', 0.20)
        self.declare_parameter('maximum_target_altitude_m', 3.0)
        self.declare_parameter('max_vertical_speed_m_s', 0.20)
        self.declare_parameter('max_vertical_accel_m_s2', 0.25)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('publish_rate_hz', 20.0)

        self._target_altitude_m = float(
            self.get_parameter('target_altitude_m').value)
        self._hold_current_altitude_on_enable = bool(
            self.get_parameter('hold_current_altitude_on_enable').value)
        self._max_xy_speed = float(
            self.get_parameter('max_xy_speed_m_s').value)
        self._max_yaw_rate = float(
            self.get_parameter('max_yaw_rate_rad_s').value)
        self._max_xy_accel = float(
            self.get_parameter('max_xy_accel_m_s2').value)
        self._max_yaw_accel = float(
            self.get_parameter('max_yaw_accel_rad_s2').value)
        self._allow_force_disarm = bool(
            self.get_parameter('allow_force_disarm').value)
        self._allow_vertical = bool(
            self.get_parameter('allow_vertical_cmd_vel').value)
        self._minimum_altitude = float(
            self.get_parameter('minimum_target_altitude_m').value)
        self._maximum_altitude = float(
            self.get_parameter('maximum_target_altitude_m').value)
        self._max_vertical_speed = float(
            self.get_parameter('max_vertical_speed_m_s').value)
        self._max_vertical_accel = float(
            self.get_parameter('max_vertical_accel_m_s2').value)
        self._cmd_timeout_s = float(
            self.get_parameter('cmd_timeout_s').value)
        self._publish_rate_hz = float(
            self.get_parameter('publish_rate_hz').value)
        self._validate_parameters()

        px4_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._local_position: Optional[VehicleLocalPosition] = None
        self._attitude: Optional[VehicleAttitude] = None
        self._vehicle_status: Optional[VehicleStatus] = None
        self._land_detected: Optional[VehicleLandDetected] = None
        self._last_cmd_time_ns: Optional[int] = None
        self._z_reset_counter: Optional[int] = None
        self._xy_reset_counter: Optional[int] = None
        self._heading_reset_counter: Optional[int] = None
        self._target_z_ned = -self._target_altitude_m
        self._xy_yaw_latched = False
        self._latched_x_ned = 0.0
        self._latched_y_ned = 0.0
        self._latched_yaw_ned = 0.0
        self._enabled = False
        self._target_forward = 0.0
        self._target_left = 0.0
        self._target_yaw_rate = 0.0
        self._target_up = 0.0
        self._active_forward = 0.0
        self._active_left = 0.0
        self._active_yaw_rate = 0.0
        self._active_up = 0.0
        self._timeout_logged = False

        self.create_subscription(
            Twist,
            self.get_parameter('cmd_vel_topic').value,
            self._on_cmd_vel,
            10,
        )
        self.create_subscription(
            VehicleLocalPosition,
            self.get_parameter('local_position_topic').value,
            self._on_local_position,
            px4_qos,
        )
        self.create_subscription(
            VehicleAttitude,
            self.get_parameter('attitude_topic').value,
            self._on_attitude,
            px4_qos,
        )
        self.create_subscription(
            VehicleStatus,
            self.get_parameter('vehicle_status_topic').value,
            self._on_vehicle_status,
            px4_qos,
        )
        self.create_subscription(
            VehicleLandDetected,
            self.get_parameter('land_detected_topic').value,
            self._on_land_detected,
            px4_qos,
        )
        self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack',
            self._on_vehicle_command_ack,
            px4_qos,
        )

        self._offboard_mode_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            px4_qos,
        )
        self._trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            px4_qos,
        )
        self._vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            px4_qos,
        )
        self.create_service(SetBool, '~/enable', self._on_enable)
        self.create_service(
            Trigger, '~/request_offboard', self._on_request_offboard)
        self.create_service(
            Trigger, '~/request_posctl', self._on_request_posctl)
        self.create_service(
            Trigger, '~/request_land', self._on_request_land)
        self.create_service(
            Trigger, '~/latch_xy_yaw', self._on_latch_xy_yaw)
        self.create_service(
            Trigger, '~/release_xy_yaw', self._on_release_xy_yaw)
        self.create_service(
            Trigger, '~/request_disarm', self._on_request_disarm)
        self.create_service(
            Trigger, '~/request_force_disarm', self._on_request_force_disarm)

        period = 1.0 / self._publish_rate_hz
        self.create_timer(period, self._publish)
        self.create_timer(2.0, self._status)

        self.get_logger().warning(
            'Adapter is DISABLED. It never arms or changes PX4 mode '
            'automatically. Enable it first, then request Offboard explicitly '
            'through /cmd_vel_to_px4/request_offboard.')

    def _validate_parameters(self) -> None:
        positive_values = {
            'target_altitude_m': self._target_altitude_m,
            'max_xy_speed_m_s': self._max_xy_speed,
            'max_yaw_rate_rad_s': self._max_yaw_rate,
            'max_xy_accel_m_s2': self._max_xy_accel,
            'max_yaw_accel_rad_s2': self._max_yaw_accel,
            'minimum_target_altitude_m': self._minimum_altitude,
            'maximum_target_altitude_m': self._maximum_altitude,
            'max_vertical_speed_m_s': self._max_vertical_speed,
            'max_vertical_accel_m_s2': self._max_vertical_accel,
            'cmd_timeout_s': self._cmd_timeout_s,
            'publish_rate_hz': self._publish_rate_hz,
        }
        for name, value in positive_values.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and greater than zero')
        if self._minimum_altitude >= self._maximum_altitude:
            raise ValueError(
                'minimum_target_altitude_m must be below maximum_target_altitude_m')
        if not self._minimum_altitude <= self._target_altitude_m <= self._maximum_altitude:
            raise ValueError('target_altitude_m must be inside altitude limits')

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _on_cmd_vel(self, msg: Twist) -> None:
        values = (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error('Rejected non-finite /cmd_vel command')
            return

        if self._xy_yaw_latched:
            # Blind descent holds the latched NED XY/yaw. Horizontal cmd_vel
            # must not become position-loop feedforward on those axes.
            self._target_forward = 0.0
            self._target_left = 0.0
            self._target_yaw_rate = 0.0
        else:
            forward, left = clamp_xy(
                float(msg.linear.x),
                float(msg.linear.y),
                self._max_xy_speed,
            )
            self._target_forward = forward
            self._target_left = left
            self._target_yaw_rate = max(
                -self._max_yaw_rate,
                min(self._max_yaw_rate, float(msg.angular.z)),
            )
        self._target_up = (
            max(-self._max_vertical_speed,
                min(self._max_vertical_speed, float(msg.linear.z)))
            if self._allow_vertical else 0.0)
        self._last_cmd_time_ns = self.get_clock().now().nanoseconds
        self._timeout_logged = False

    def _on_local_position(self, msg: VehicleLocalPosition) -> None:
        if self._z_reset_counter is None:
            self._z_reset_counter = int(msg.z_reset_counter)
        elif int(msg.z_reset_counter) != self._z_reset_counter:
            # PX4 delta_z is new estimate - old estimate. Move the target by
            # the same delta to preserve the same physical altitude.
            self._target_z_ned += float(msg.delta_z)
            self.get_logger().warning(
                'PX4 EKF Z reset detected: '
                f'{self._z_reset_counter}->{msg.z_reset_counter}; '
                f'target_z += {msg.delta_z:.3f} m')
            self._z_reset_counter = int(msg.z_reset_counter)
        if self._xy_reset_counter is None:
            self._xy_reset_counter = int(msg.xy_reset_counter)
        elif int(msg.xy_reset_counter) != self._xy_reset_counter:
            if self._xy_yaw_latched:
                self._latched_x_ned += float(msg.delta_xy[0])
                self._latched_y_ned += float(msg.delta_xy[1])
            self._xy_reset_counter = int(msg.xy_reset_counter)
        if self._heading_reset_counter is None:
            self._heading_reset_counter = int(msg.heading_reset_counter)
        elif int(msg.heading_reset_counter) != self._heading_reset_counter:
            if self._xy_yaw_latched:
                self._latched_yaw_ned += float(msg.delta_heading)
                self._latched_yaw_ned = math.atan2(
                    math.sin(self._latched_yaw_ned),
                    math.cos(self._latched_yaw_ned))
            self._heading_reset_counter = int(msg.heading_reset_counter)
        self._local_position = msg

    def _on_vehicle_status(self, msg: VehicleStatus) -> None:
        self._vehicle_status = msg

    def _on_land_detected(self, msg: VehicleLandDetected) -> None:
        self._land_detected = msg

    def _on_vehicle_command_ack(self, msg: VehicleCommandAck) -> None:
        if int(msg.command) not in (
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM):
            return
        result = vehicle_command_result_text(msg.result)
        log = self.get_logger().info
        if msg.result not in (
            VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
            VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
        ):
            log = self.get_logger().error
        command_name = (
            'mode request'
            if int(msg.command) == VehicleCommand.VEHICLE_CMD_DO_SET_MODE
            else 'arm/disarm request')
        log(
            f'PX4 {command_name} ACK: {result} '
            f'param1={msg.result_param1} param2={msg.result_param2}')

    def _on_attitude(self, msg: VehicleAttitude) -> None:
        self._attitude = msg

    def _heading_ned(self) -> Optional[float]:
        if self._attitude is None:
            return None
        try:
            return px4_quaternion_to_heading_ned(self._attitude.q)
        except ValueError:
            return None

    def _publish_vehicle_command(
            self, command_id: int, param1: float = 0.0,
            param2: float = 0.0, param3: float = 0.0) -> None:
        command = VehicleCommand()
        command.timestamp = self._now_us()
        command.param1 = float(param1)
        command.param2 = float(param2)
        command.param3 = float(param3)
        command.param4 = 0.0
        command.param5 = 0.0
        command.param6 = 0.0
        command.param7 = 0.0
        command.command = int(command_id)
        command.target_system = 1
        command.target_component = 1
        command.source_system = 1
        command.source_component = 1
        command.confirmation = 0
        command.from_external = True
        self._vehicle_command_pub.publish(command)

    def _position_is_valid(self) -> bool:
        position = self._local_position
        return bool(
            position is not None
            and position.xy_valid
            and position.z_valid
            and all(math.isfinite(value) for value in (
                position.x,
                position.y,
                position.z,
            ))
        )

    def _on_enable(
        self,
        request: SetBool.Request,
        response: SetBool.Response,
    ) -> SetBool.Response:
        if request.data:
            if not self._position_is_valid() or self._heading_ned() is None:
                response.success = False
                response.message = (
                    'PX4 local position/attitude is not valid; adapter remains disabled')
                return response

            self._target_z_ned = initial_target_z_ned(
                self._local_position.z,
                self._target_altitude_m,
                self._hold_current_altitude_on_enable,
            )
            self._enabled = True
            self._zero_motion()
            response.success = True
            response.message = (
                f'enabled; target altitude={-self._target_z_ned:.2f} m, '
                'now wait for heartbeat before selecting Offboard')
            self.get_logger().warning(response.message)
            return response

        self._enabled = False
        self._zero_motion()
        self._xy_yaw_latched = False
        response.success = True
        response.message = 'disabled; Offboard heartbeat/setpoint publishing stopped'
        self.get_logger().warning(response.message)
        return response

    def _on_request_offboard(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        if not self._enabled:
            response.success = False
            response.message = 'adapter is disabled; enable it first'
            return response

        status = self._vehicle_status
        if status is None:
            response.success = False
            response.message = 'PX4 vehicle status has not been received'
            return response
        if status.failsafe:
            response.success = False
            response.message = 'PX4 is in failsafe; Offboard request not sent'
            return response
        if not status.pre_flight_checks_pass:
            response.success = False
            response.message = 'PX4 preflight checks have not passed'
            return response

        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            1.0,  # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            6.0,  # PX4 custom main mode: OFFBOARD
        )

        response.success = True
        response.message = (
            'Offboard mode request published; verify PX4 ACK and nav_state=14')
        self.get_logger().warning(response.message)
        return response

    def _on_request_posctl(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        status = self._vehicle_status
        if status is None:
            response.success = False
            response.message = 'PX4 vehicle status has not been received'
            return response
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            1.0,  # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            3.0,  # PX4 custom main mode: POSCTL
        )
        response.success = True
        response.message = 'POSCTL mode request published; verify nav_state=2'
        self.get_logger().warning(response.message)
        return response

    def _on_request_land(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        status = self._vehicle_status
        if (status is None or not land_request_allowed(
                self._enabled, self._xy_yaw_latched,
                status.arming_state == VehicleStatus.ARMING_STATE_ARMED,
                int(status.nav_state), self._position_is_valid())):
            response.success = False
            response.message = (
                'Land requires armed Offboard, enabled adapter, latched '
                'XY/yaw and valid local position')
            return response
        # Same AUTO/LAND custom-mode request used by QGC; the PID checks
        # NAVIGATION_STATE_AUTO_LAND before treating the handoff as accepted.
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 209.0, 4.0, 6.0)
        response.success = True
        response.message = 'PX4 Land mode requested; verify nav_state=18'
        self.get_logger().warning(response.message)
        return response

    def _on_latch_xy_yaw(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        position = self._local_position
        heading = self._heading_ned()
        if not self._enabled:
            response.success = False
            response.message = 'adapter is disabled; XY/yaw was not latched'
            return response
        if not self._position_is_valid() or heading is None:
            response.success = False
            response.message = 'PX4 local position/attitude is invalid'
            return response
        self._latched_x_ned = float(position.x)
        self._latched_y_ned = float(position.y)
        self._latched_yaw_ned = float(heading)
        self._xy_yaw_latched = True
        self._zero_motion()
        response.success = True
        response.message = (
            f'latched NED XY=({self._latched_x_ned:.3f}, '
            f'{self._latched_y_ned:.3f}) yaw={self._latched_yaw_ned:.3f}')
        self.get_logger().warning(response.message)
        return response

    def _on_release_xy_yaw(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        self._xy_yaw_latched = False
        self._zero_motion()
        response.success = True
        response.message = 'released latched XY/yaw; velocity control restored'
        self.get_logger().warning(response.message)
        return response

    def _on_request_disarm(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        if self._land_detected is None or not self._land_detected.landed:
            response.success = False
            response.message = 'PX4 has not confirmed landed; disarm blocked'
            return response
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0)
        response.success = True
        response.message = 'disarm request published after landed confirmation'
        self.get_logger().warning(response.message)
        return response

    def _on_request_force_disarm(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Disarm without PX4 landed=true; off unless a SITL profile allows."""
        del request
        if not force_disarm_allowed(self._allow_force_disarm, self._enabled):
            response.success = False
            response.message = 'force disarm is not allowed in this profile'
            return response
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0,
            PX4_FORCE_ARM_DISARM_MAGIC)
        response.success = True
        response.message = 'force disarm published (simulation profile)'
        self.get_logger().warning(response.message)
        return response

    def _zero_motion(self) -> None:
        self._target_forward = 0.0
        self._target_left = 0.0
        self._target_yaw_rate = 0.0
        self._target_up = 0.0
        self._active_forward = 0.0
        self._active_left = 0.0
        self._active_yaw_rate = 0.0
        self._active_up = 0.0
        self._last_cmd_time_ns = None
        self._timeout_logged = False

    def _command_timed_out(self) -> bool:
        if self._last_cmd_time_ns is None:
            return True
        age_s = (
            self.get_clock().now().nanoseconds - self._last_cmd_time_ns
        ) / 1e9
        return age_s > self._cmd_timeout_s

    def _apply_timeout(self) -> None:
        if not self._command_timed_out():
            return
        self._target_forward = 0.0
        self._target_left = 0.0
        self._target_yaw_rate = 0.0
        self._target_up = 0.0
        if self._last_cmd_time_ns is not None and not self._timeout_logged:
            if self._xy_yaw_latched:
                self.get_logger().warning(
                    '/cmd_vel timeout: zeroing vertical velocity; holding latched XY/yaw')
            else:
                self.get_logger().warning(
                    '/cmd_vel timeout: braking XY/yaw command to zero; holding altitude')
            self._timeout_logged = True

    def _publish(self) -> None:
        if not self._enabled:
            return
        status = self._vehicle_status
        if not offboard_setpoints_allowed(
                None if status is None else int(status.nav_state)):
            self.get_logger().info(
                'PX4 AUTO_LAND active; Offboard setpoints paused',
                throttle_duration_sec=5.0,
            )
            return

        position = self._local_position
        heading_ned = self._heading_ned()
        if not self._position_is_valid() or heading_ned is None:
            self.get_logger().error(
                'Lost valid PX4 position/attitude; stopping Offboard setpoints',
                throttle_duration_sec=2.0,
            )
            return

        self._apply_timeout()
        dt = 1.0 / self._publish_rate_hz
        self._active_forward, self._active_left = slew_xy(
            self._active_forward,
            self._active_left,
            self._target_forward,
            self._target_left,
            self._max_xy_accel * dt,
        )
        yaw_delta = self._max_yaw_accel * dt
        yaw_error = self._target_yaw_rate - self._active_yaw_rate
        self._active_yaw_rate += max(-yaw_delta, min(yaw_delta, yaw_error))
        vertical_delta = self._max_vertical_accel * dt
        vertical_error = self._target_up - self._active_up
        self._active_up += max(
            -vertical_delta, min(vertical_delta, vertical_error))
        if self._allow_vertical and not self._xy_yaw_latched:
            # ROS cmd_vel Z is positive up. Integrate it into a bounded NED Z
            # position target so a lost command naturally becomes altitude hold.
            self._target_z_ned = integrate_altitude_target(
                self._target_z_ned, self._active_up, dt,
                self._minimum_altitude, self._maximum_altitude)

        velocity_north, velocity_east = body_flu_to_ned_velocity(
            self._active_forward,
            self._active_left,
            heading_ned,
        )

        mode = OffboardControlMode()
        mode.timestamp = self._now_us()
        # mc_pos_control is selected by either flag. TrajectorySetpoint NaNs
        # choose position vs velocity per axis (PX4 v1.17 multicopter).
        mode.position = True
        mode.velocity = True
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.thrust_and_torque = False
        mode.direct_actuator = False
        self._offboard_mode_pub.publish(mode)

        nan = float('nan')
        setpoint = TrajectorySetpoint()
        setpoint.timestamp = mode.timestamp
        if self._xy_yaw_latched:
            position, velocity, yaw = latched_position_velocity(
                self._latched_x_ned,
                self._latched_y_ned,
                self._latched_yaw_ned,
                self._active_up,
            )
            setpoint.position = list(position)
            setpoint.velocity = list(velocity)
            setpoint.yaw = yaw
            setpoint.yawspeed = nan
        else:
            setpoint.position = [nan, nan, float(self._target_z_ned)]
            setpoint.velocity = [velocity_north, velocity_east, nan]
            setpoint.yaw = nan
            setpoint.yawspeed = ros_yaw_rate_to_ned(
                self._active_yaw_rate)
        setpoint.acceleration = [nan, nan, nan]
        setpoint.jerk = [nan, nan, nan]
        self._trajectory_pub.publish(setpoint)

    def _status(self) -> None:
        position = self._local_position
        altitude = (
            'unknown' if position is None or not position.z_valid
            else f'{max(0.0, -float(position.z)):.2f}m'
        )
        nav_state = (
            'unknown' if self._vehicle_status is None
            else str(int(self._vehicle_status.nav_state))
        )
        landed = (
            'unknown' if self._land_detected is None
            else str(bool(self._land_detected.landed)).lower()
        )
        self.get_logger().info(
            f'enabled={self._enabled} altitude={altitude} '
            f'target={-self._target_z_ned:.2f}m nav_state={nav_state} '
            f'xy_yaw_latched={self._xy_yaw_latched} landed={landed} '
            f'active_cmd=[{self._active_forward:.2f} forward, '
            f'{self._active_left:.2f} left, '
            f'{self._active_up:.2f} up, '
            f'{self._active_yaw_rate:.2f} yaw]')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelToPx4()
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
