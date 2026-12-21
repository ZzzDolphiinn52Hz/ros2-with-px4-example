#!/usr/bin/env python3
"""Drive the Gazebo deck and publish ground truth for scoring only.

The deck stays still until ``~/start`` is called. Nothing in the control stack
may subscribe to the ``/uav/sim/truth`` topics.
"""

from __future__ import annotations

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist as GzTwist
from gz.transport13 import Node as GzNode
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_srvs.srv import Trigger

from .platform_path import PATHS, ramp_speed, yaw_rate


class PlatformDriver(Node):
    def __init__(self) -> None:
        super().__init__('platform_driver')
        for name, value in (('speed_m_s', 0.5), ('accel_m_s2', 0.5),
                            ('path', 'straight'), ('loop_side_m', 4.0),
                            ('loop_radius_m', 4.0),
                            ('world', 'aruco_moving_landing'),
                            ('platform_model', 'aruco_moving_platform'),
                            ('vehicle_model', 'x500_uavcup_aruco')):
            self.declare_parameter(name, value)

        def value(name):
            return self.get_parameter(name).value

        self._speed = float(value('speed_m_s'))
        self._accel = float(value('accel_m_s2'))
        self._path = str(value('path'))
        self._side = float(value('loop_side_m'))
        self._radius = float(value('loop_radius_m'))
        if not (0 <= self._speed <= 2.0 and self._accel > 0
                and self._path in PATHS):
            raise ValueError('invalid platform speed, acceleration or path')
        self._platform = str(value('platform_model'))
        self._vehicle = str(value('vehicle_model'))
        self._moving = False
        self._sim_time = None
        self._last_time = None
        self._elapsed = 0.0
        self._distance = 0.0
        self._latest = None

        self._truth = {
            self._platform: self.create_publisher(
                PoseStamped, '/uav/sim/truth/platform', 10),
            self._vehicle: self.create_publisher(
                PoseStamped, '/uav/sim/truth/vehicle', 10),
        }
        self._gz = GzNode()
        self._command = self._gz.advertise(
            f'/model/{self._platform}/cmd_vel', GzTwist)
        self._pose_topic = f'/world/{value("world")}/dynamic_pose/info'
        self._gz.subscribe(Pose_V, self._pose_topic, self._on_poses)
        self.create_service(Trigger, '~/start', self._on_start)
        self.create_service(Trigger, '~/stop', self._on_stop)
        self.create_timer(0.02, self._tick)

    def _on_poses(self, message: Pose_V) -> None:
        # Gazebo transport thread: only keep the newest message.
        self._latest = message

    def _on_start(self, request, response):
        del request
        self._moving = True
        self._elapsed = 0.0
        self._distance = 0.0
        self._last_time = self._sim_time
        response.success = True
        response.message = (
            f'platform started: {self._path} at {self._speed:.2f} m/s')
        return response

    def _on_stop(self, request, response):
        del request
        self._moving = False
        response.success = True
        response.message = 'platform stopped'
        return response

    def _tick(self) -> None:
        message, self._latest = self._latest, None
        if message is not None:
            stamp = message.header.stamp
            self._sim_time = stamp.sec + stamp.nsec * 1e-9
            for pose in message.pose:
                publisher = self._truth.get(pose.name)
                if publisher is None:
                    continue
                out = PoseStamped()
                out.header.stamp.sec = int(stamp.sec)
                out.header.stamp.nanosec = int(stamp.nsec)
                out.header.frame_id = 'gz_world_enu'
                p, q = out.pose.position, out.pose.orientation
                p.x, p.y, p.z = (pose.position.x, pose.position.y,
                                 pose.position.z)
                q.x, q.y, q.z, q.w = (
                    pose.orientation.x, pose.orientation.y,
                    pose.orientation.z, pose.orientation.w)
                publisher.publish(out)

        twist = GzTwist()
        if self._moving and self._sim_time is not None:
            if self._last_time is None:
                self._last_time = self._sim_time
            dt = max(0.0, self._sim_time - self._last_time)
            self._last_time = self._sim_time
            self._elapsed += dt
            speed = ramp_speed(self._elapsed, self._speed, self._accel)
            self._distance += speed * dt
            twist.linear.x = speed
            twist.angular.z = yaw_rate(
                self._distance, speed, self._path, self._side, self._radius)
        self._command.publish(twist)

    def stop_transport(self) -> None:
        self._moving = False
        self._command.publish(GzTwist())
        self._gz.unsubscribe(self._pose_topic)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlatformDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_transport()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
