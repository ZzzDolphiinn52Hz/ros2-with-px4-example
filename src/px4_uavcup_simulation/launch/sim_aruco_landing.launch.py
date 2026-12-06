#!/usr/bin/env python3
"""Full simulated ArUco landing stack with all motion gates disabled.

This launch mirrors the real ArUco vehicle pipeline. It replaces only the
Picamera2 socket camera with the Gazebo Harmonic camera adapter. Neither the
landing PID nor the PX4 adapter is enabled by this launch.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    perception_share = get_package_share_directory('px4_uavcup_perception')
    control_share = get_package_share_directory('px4_uavcup_control')
    bridge_share = get_package_share_directory('px4_uavcup_px4_bridge')
    simulation_share = get_package_share_directory('px4_uavcup_simulation')

    aruco_config = os.path.join(perception_share, 'config', 'aruco.yaml')
    landing_config = os.path.join(control_share, 'config', 'landing.yaml')
    px4_bridge_config = os.path.join(
        bridge_share, 'config', 'px4_bridge.yaml')
    camera_bridge_config = os.path.join(
        simulation_share, 'config', 'gz_bridge.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'publish_debug_image', default_value='false'),
        Node(
            package='px4_uavcup_simulation',
            executable='gz_camera_bridge',
            name='gazebo_down_camera_bridge',
            output='screen',
            parameters=[camera_bridge_config, {
                'gz_clock_topic': '/world/aruco_landing/clock',
            }],
        ),
        Node(
            package='px4_uavcup_perception',
            executable='aruco_detector_node',
            name='aruco_detector_node',
            output='screen',
            parameters=[aruco_config, {
                'input_mode': 'ros_topic',
                'image_topic': '/camera/down/image_raw',
                'camera_info_topic': '/camera/down/camera_info',
                'camera_frame_id': 'down_camera_optical_frame',
                # Gazebo carries the 250 mm simulation target. The real Pi
                # profile keeps the calibrated 80 mm target in aruco.yaml.
                'marker_size_m': 0.25,
                'secondary_marker_id': 1,
                'secondary_marker_size_m': 0.08,
                'publish_debug_topics': True,
                'publish_debug_image': ParameterValue(
                    LaunchConfiguration('publish_debug_image'),
                    value_type=bool),
            }],
        ),
        Node(
            package='px4_uavcup_control',
            executable='aruco_landing_pid_node',
            name='aruco_landing_pid',
            output='screen',
            parameters=[landing_config, {
                'capture_clock_topic': '/uav/sim/clock',
                'secondary_pose_topic': '/uav/aruco/secondary_pose',
                'secondary_switch_distance_m': 0.8,
                'maximum_descent_speed_m_s': 0.10,
                'secondary_maximum_descent_speed_m_s': 0.05,
                # Continue tracking ID 1 to 0.40 m camera range (~25 cm
                # gripper clearance), then latch XY/yaw and continue PID Z
                # descent to contact. 0.30 m was marginal against the PX4
                # 0.20 m minimum-altitude clamp (bag landing_20261206_222318
                # stalled ~70 s at 0.35-0.41 m).
                'visual_land_handoff_enabled': True,
                'visual_land_handoff_range_m': 0.40,
                'px4_land_handoff_enabled': True,
                # PX4 reports ground_contact in Offboard only for descent
                # setpoints >= 1.1 * LNDMC_Z_VEL_MAX (0.275 m/s). At 0.05 m/s
                # the PID requests Land after a sustained stalled descent
                # (touchdown_* defaults in aruco_pid_node.py); disarm still
                # needs PX4 landed=true. Without evidence it aborts to hold.
                'visual_final_descent_timeout_s': 30.0,
            }],
        ),
        Node(
            package='px4_uavcup_px4_bridge',
            executable='cmd_vel_to_px4',
            name='cmd_vel_to_px4',
            output='screen',
            parameters=[px4_bridge_config],
        ),
    ])
