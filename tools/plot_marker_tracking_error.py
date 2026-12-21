"""Plot ArUco marker-relative tracking error from a landing rosbag."""

from pathlib import Path
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


BAG = Path('artifacts/gazebo_aruco_landing/landing_20261206_001838')
OUTPUT = Path('artifacts/gazebo_aruco_landing/marker_tracking_error_20261206_001838.png')


def marker_yaw_error(q):
    x, y, z, w = np.asarray(q, dtype=float)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm < 1e-6:
        return float('nan')
    x, y, z, w = np.asarray(q, dtype=float) / norm
    marker_right_camera = np.array([
        1.0 - 2.0 * (y*y + z*z),
        2.0 * (x*y + w*z),
        2.0 * (x*z - w*y),
    ])
    # The down-camera rotation maps camera x/y to body -Y/-X.
    marker_right_body = np.array([
        -marker_right_camera[1], -marker_right_camera[0],
        -marker_right_camera[2],
    ])
    if np.linalg.norm(marker_right_body[:2]) < 0.2:
        return float('nan')
    return math.atan2(marker_right_body[0], -marker_right_body[1])


def main():
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    topic_types = {item.name: item.type
                   for item in reader.get_all_topics_and_types()}
    pose_topic = '/uav/aruco/target_pose'
    state_topic = '/uav/aruco/landing_state'
    status_topic = '/uav/aruco/landing_status'
    poses = []
    states = []
    status_events = []
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic == pose_topic:
            msg = deserialize_message(data, get_message(topic_types[topic]))
            p = msg.pose.position
            q = msg.pose.orientation
            # Camera optical x-right/y-down/z-forward to body FLU:
            # forward=-camera_y, left=-camera_x, down=-camera_z.
            forward, left, down = -p.y, -p.x, -p.z
            poses.append((timestamp / 1e9, forward, left, -down,
                          marker_yaw_error((q.x, q.y, q.z, q.w))))
        elif topic == state_topic:
            msg = deserialize_message(data, get_message(topic_types[topic]))
            if not states or states[-1][1] != msg.data:
                states.append((timestamp / 1e9, msg.data))
        elif topic == status_topic:
            msg = deserialize_message(data, get_message(topic_types[topic]))
            values = {item.key: item.value for status in msg.status
                      for item in status.values}
            state = values.get('state', '')
            reason = values.get('abort_reason', '')
            if (not status_events
                    or state != status_events[-1][1]
                    or reason != status_events[-1][2]):
                status_events.append((timestamp / 1e9, state, reason))

    if not poses:
        raise RuntimeError('rosbag has no ArUco target poses')
    data = np.asarray(poses)
    time_s = data[:, 0] - data[0, 0]
    forward, left, range_m, yaw = data[:, 1:].T
    horizontal = np.hypot(forward, left)

    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    axes[0].plot(time_s, forward, label='Forward (+X body FLU)')
    axes[0].axhline(0, color='gray', linewidth=0.8)
    axes[0].set_ylabel('X error (m)')
    axes[0].legend(loc='upper right')
    axes[1].plot(time_s, left, label='Left (+Y body FLU)', color='tab:orange')
    axes[1].axhline(0, color='gray', linewidth=0.8)
    axes[1].set_ylabel('Y error (m)')
    axes[1].legend(loc='upper right')
    axes[2].plot(time_s, horizontal, label='Horizontal error', color='black')
    axes[2].plot(time_s, range_m, label='Camera-marker range', alpha=0.6)
    axes[2].set_ylabel('Distance (m)')
    axes[2].legend(loc='upper right')
    axes[3].plot(time_s, np.degrees(yaw), label='Marker yaw error')
    axes[3].axhline(0, color='gray', linewidth=0.8)
    axes[3].set_ylabel('Yaw error (deg)')
    axes[3].set_xlabel('Seconds since first recorded marker pose')
    axes[3].legend(loc='upper right')
    for axis in axes:
        axis.grid(True, alpha=0.3)
        for event_time, state in states:
            if state == 'visual_approach':
                axis.axvline(event_time - data[0, 0], color='green',
                             linestyle='--', alpha=0.35)
            elif state == 'abort':
                axis.axvline(event_time - data[0, 0], color='red',
                             linestyle=':', alpha=0.5)
    fig.suptitle('ArUco marker-relative tracking error | rosbag 2026-12-06')
    fig.text(0.01, 0.01,
             'Body FLU: X=forward, Y=left. Zero means marker is centered. '
             'Green=visual approach, red=abort.', fontsize=9)
    fig.tight_layout(rect=(0, 0.025, 1, 0.97))
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUTPUT, dpi=180)
    plt.close(fig)

    visual = np.zeros(len(data), dtype=bool)
    for i, t in enumerate(data[:, 0]):
        active = [state for event_t, state in states if event_t <= t]
        visual[i] = bool(active and active[-1] == 'visual_approach')
    print(f'output={OUTPUT} poses={len(data)} '
          f'visual_approach_poses={visual.sum()}')
    for label, values in (
            ('forward_x_m', forward[visual]),
            ('left_y_m', left[visual]),
            ('horizontal_m', horizontal[visual]),
            ('yaw_deg', np.degrees(yaw[visual]))):
        values = values[np.isfinite(values)]
        if len(values):
            print(f'{label}: rmse={np.sqrt(np.mean(values**2)):.3f} '
                  f'max_abs={np.max(np.abs(values)):.3f} '
                  f'min={np.min(values):.3f} max={np.max(values):.3f} n={len(values)}')
    print('states:', [(round(t - data[0, 0], 2), s) for t, s in states])
    print('status:', [(round(t - data[0, 0], 2), s, r)
                       for t, s, r in status_events])


if __name__ == '__main__':
    main()
