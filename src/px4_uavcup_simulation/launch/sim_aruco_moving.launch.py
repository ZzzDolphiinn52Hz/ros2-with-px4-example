#!/usr/bin/env python3
"""Moving-deck follow and landing stack with all motion gates disabled.

Simulation only. It reuses the camera bridge, detector and PX4 adapter of the
static profile and replaces the static landing node with the follower. The
faster adapter limits and the force disarm are overrides of this launch only.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    def share(package, *parts):
        return os.path.join(get_package_share_directory(package), *parts)

    def number(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    world = 'aruco_moving_landing'
    return LaunchDescription([
        DeclareLaunchArgument('filter_model', default_value='cv'),
        DeclareLaunchArgument('platform_speed', default_value='0.5'),
        DeclareLaunchArgument('platform_path', default_value='straight'),
        DeclareLaunchArgument('publish_debug_image', default_value='false'),
        Node(
            package='px4_uavcup_simulation',
            executable='gz_camera_bridge',
            name='gazebo_down_camera_bridge',
            output='screen',
            parameters=[
                share('px4_uavcup_simulation', 'config', 'gz_bridge.yaml'),
                {'gz_clock_topic': f'/world/{world}/clock'}],
        ),
        Node(
            package='px4_uavcup_simulation',
            executable='platform_driver',
            name='platform_driver',
            output='screen',
            parameters=[{
                'world': world,
                'speed_m_s': number('platform_speed'),
                'path': LaunchConfiguration('platform_path'),
            }],
        ),
        Node(
            package='px4_uavcup_perception',
            executable='aruco_detector_node',
            name='aruco_detector_node',
            output='screen',
            parameters=[share('px4_uavcup_perception', 'config', 'aruco.yaml'), {
                'input_mode': 'ros_topic',
                'image_topic': '/camera/down/image_raw',
                'camera_info_topic': '/camera/down/camera_info',
                'camera_frame_id': 'down_camera_optical_frame',
                'marker_size_m': 0.25,
                'secondary_marker_id': 1,
                'secondary_marker_size_m': 0.08,
                # The 15 Hz cap drops every frame that arrives early.
                'maximum_processing_rate_hz': 30.0,
                'publish_debug_topics': True,
                'publish_debug_image': ParameterValue(
                    LaunchConfiguration('publish_debug_image'),
                    value_type=bool),
            }],
        ),
        Node(
            package='px4_uavcup_control',
            executable='aruco_follow_node',
            name='aruco_follow',
            output='screen',
            parameters=[share('px4_uavcup_control', 'config', 'follow.yaml'), {
                'capture_clock_topic': '/uav/sim/clock',
                'filter_model': LaunchConfiguration('filter_model'),
                # The simulated lens is 9 cm below the body origin.
                'camera_position_body_flu_m': [0.0, 0.0, -0.09],
            }],
        ),
        Node(
            package='px4_uavcup_px4_bridge',
            executable='cmd_vel_to_px4',
            name='cmd_vel_to_px4',
            output='screen',
            parameters=[
                share('px4_uavcup_px4_bridge', 'config', 'px4_bridge.yaml'), {
                    'max_xy_speed_m_s': 2.5,
                    'max_xy_accel_m_s2': 3.0,
                    'max_yaw_rate_rad_s': 1.0,
                    'max_yaw_accel_rad_s2': 2.0,
                    'max_vertical_speed_m_s': 0.6,
                    'max_vertical_accel_m_s2': 1.2,
                    'allow_force_disarm': True,
                }],
        ),
    ])
