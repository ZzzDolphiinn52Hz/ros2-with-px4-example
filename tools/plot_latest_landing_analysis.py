"""Plot the latest SITL landing rosbag and PX4 ULog together."""

from pathlib import Path
import math
import site
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
sys.path.append(site.getusersitepackages())
from pyulog import ULog
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


BAG = Path('artifacts/gazebo_aruco_landing/landing_20261206_003357')
ULOG = Path('/home/dolphiinn/Documents/px4-myself/firmware/PX4-Autopilot/'
            'build/px4_sitl_default/rootfs/log/2026-12-05/17_33_16.ulg')
OUT = Path('artifacts/gazebo_aruco_landing')


def marker_yaw_error(q):
    x, y, z, w = np.asarray(q, dtype=float)
    norm = np.linalg.norm([x, y, z, w])
    if norm < 1e-6:
        return np.nan
    x, y, z, w = np.asarray([x, y, z, w]) / norm
    right_camera = np.array([
        1 - 2 * (y*y + z*z), 2 * (x*y + w*z),
        2 * (x*z - w*y)])
    right_body = np.array([-right_camera[1], -right_camera[0],
                           -right_camera[2]])
    if np.hypot(right_body[0], right_body[1]) < 0.2:
        return np.nan
    return math.atan2(right_body[0], -right_body[1])


def read_bag():
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {item.name: item.type
             for item in reader.get_all_topics_and_types()}
    poses, states, statuses = [], [], []
    wanted = {'/uav/aruco/target_pose', '/uav/aruco/landing_state',
              '/uav/aruco/landing_status'}
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic not in wanted:
            continue
        message = deserialize_message(data, get_message(types[topic]))
        time_s = timestamp / 1e9
        if topic == '/uav/aruco/target_pose':
            p, q = message.pose.position, message.pose.orientation
            poses.append((time_s, -p.y, -p.x, p.z,
                          marker_yaw_error((q.x, q.y, q.z, q.w))))
        elif topic == '/uav/aruco/landing_state':
            if not states or states[-1][1] != message.data:
                states.append((time_s, message.data))
        else:
            values = {item.key: item.value
                      for status in message.status for item in status.values}
            current = values.get('state', '')
            reason = values.get('abort_reason', '')
            if (not statuses or current != statuses[-1][1]
                    or reason != statuses[-1][2]):
                statuses.append((time_s, current, reason, values))
    return np.asarray(poses), states, statuses


def read_ulog():
    log = ULog(str(ULOG), ['vehicle_local_position', 'vehicle_status',
                           'vehicle_land_detected'])
    boot = log.msg_info_dict['boot_time_utc_us']

    def data(name):
        values = log.get_dataset(name).data
        return values, (values['timestamp'].astype(float) + boot) / 1e6

    position, position_time = data('vehicle_local_position')
    status, status_time = data('vehicle_status')
    landed, landed_time = data('vehicle_land_detected')
    offboard_indices = np.flatnonzero(
        (status['nav_state'] == 14)
        & np.r_[True, status['nav_state'][:-1] != 14])
    if not len(offboard_indices):
        raise RuntimeError('No PX4 Offboard transition in ULog')
    start = status_time[offboard_indices[0]]
    disarm_indices = np.flatnonzero(
        (status_time > start) & (status['arming_state'] == 1)
        & np.r_[True, status['arming_state'][:-1] != 1])
    end = status_time[disarm_indices[0]] if len(disarm_indices) else position_time[-1]
    selected = (position_time >= start) & (position_time <= end)
    mode_changes = []
    for index in np.flatnonzero(status['nav_state'][1:] != status['nav_state'][:-1]) + 1:
        if start <= status_time[index] <= end:
            mode_changes.append((status_time[index] - start,
                                 int(status['nav_state'][index])))
    landed_changes = []
    for index in np.flatnonzero(landed['landed'][1:] != landed['landed'][:-1]) + 1:
        if start <= landed_time[index] <= end:
            landed_changes.append((landed_time[index] - start,
                                   bool(landed['landed'][index])))
    return position, position_time, selected, start, end, mode_changes, landed_changes


def plot_marker(poses, states, statuses):
    t = poses[:, 0] - poses[0, 0]
    forward, left, range_m, yaw = poses[:, 1:].T
    horizontal = np.hypot(forward, left)
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    series = ((forward, 'X marker error (m)', 'tab:blue'),
              (left, 'Y marker error (m)', 'tab:orange'),
              (horizontal, 'Horizontal marker error (m)', 'black'),
              (np.degrees(yaw), 'Marker yaw error (deg)', 'tab:blue'))
    for axis, (values, label, color) in zip(axes, series):
        axis.plot(t, values, color=color, label=label)
        axis.axhline(0, color='gray', linewidth=0.8)
        axis.set_ylabel(label)
        axis.grid(True, alpha=0.3)
    axes[2].plot(t, range_m, color='tab:green', alpha=0.55,
                 label='Camera-marker range (m)')
    axes[2].legend(loc='upper right')
    for axis in axes:
        for event_time, state in states:
            x = event_time - poses[0, 0]
            if state == 'visual_approach':
                axis.axvline(x, color='green', linestyle='--', alpha=0.35)
            elif state in ('blind_final_descent', 'px4_land'):
                axis.axvline(x, color='purple', linestyle='--', alpha=0.4)
            elif state == 'abort':
                axis.axvline(x, color='red', linestyle=':', alpha=0.5)
    axes[-1].set_xlabel('Seconds since first marker pose in rosbag')
    fig.suptitle('Marker-relative error | latest landing rosbag')
    fig.tight_layout()
    path = OUT / 'marker_tracking_error_20261206_003357.png'
    fig.savefig(path, dpi=180)
    plt.close(fig)
    return path


def plot_ulog(position, position_time, selected, start, end,
              mode_changes, landed_changes):
    t = position_time[selected] - start
    north, east = position['x'][selected], position['y'][selected]
    altitude = -position['z'][selected]
    fig = plt.figure(figsize=(11, 7.5))
    axis = fig.add_subplot(111, projection='3d')
    scatter = axis.scatter(north[::8], east[::8], altitude[::8],
                           c=t[::8], cmap='viridis', s=8)
    axis.plot(north, east, altitude, color='steelblue', linewidth=0.9)
    axis.scatter([north[0]], [east[0]], [altitude[0]], color='green', s=80,
                 label='Offboard/PID window')
    axis.scatter([north[-1]], [east[-1]], [altitude[-1]], color='red',
                 marker='X', s=110, label='Disarmed')
    axis.set(xlabel='North (m)', ylabel='East (m)',
             zlabel='PX4 local altitude (m)',
             title='PX4 SITL trajectory | latest landing ULog')
    axis.view_init(elev=22, azim=-58)
    axis.legend()
    fig.colorbar(scatter, ax=axis, shrink=0.65,
                 label='Seconds since Offboard transition')
    fig.tight_layout()
    path = OUT / 'pid_trajectory_20261206_003357.png'
    fig.savefig(path, dpi=180, bbox_inches='tight')
    plt.close(fig)

    axis = plt.figure(figsize=(12, 6)).add_subplot(111)
    axis.plot(t, altitude, label='PX4 local altitude', linewidth=1.2)
    axis.set(xlabel='Seconds since Offboard transition',
             ylabel='Altitude (m)',
             title='Landing height and PX4 mode transitions')
    axis.grid(True, alpha=0.3)
    for event_time, mode in mode_changes:
        axis.axvline(event_time, color='tab:purple', linestyle='--', alpha=0.55)
        axis.text(event_time, np.nanmax(altitude), f' nav={mode}', rotation=90,
                  va='top', fontsize=8)
    for event_time, is_landed in landed_changes:
        if is_landed:
            axis.axvline(event_time, color='red', linestyle=':', linewidth=1.4,
                         label='PX4 landed')
    axis.legend(loc='upper right')
    phase_path = OUT / 'landing_height_modes_20261206_003357.png'
    axis.figure.tight_layout()
    axis.figure.savefig(phase_path, dpi=180)
    plt.close(axis.figure)
    return path, phase_path


def main():
    poses, states, statuses = read_bag()
    position, position_time, selected, start, end, mode_changes, landed_changes = read_ulog()
    paths = (plot_marker(poses, states, statuses),
             *plot_ulog(position, position_time, selected, start, end,
                        mode_changes, landed_changes))
    print('outputs:', *paths, sep='\n')
    print(f'ulog_duration_s={end-start:.2f} '
          f'height_min={np.min(-position["z"][selected]):.3f} '
          f'height_max={np.max(-position["z"][selected]):.3f}')
    print('bag_states:', [(round(t - poses[0, 0], 2), s) for t, s in states])
    print('ulog_modes:', [(round(t, 2), mode) for t, mode in mode_changes])
    print('landed:', landed_changes)


if __name__ == '__main__':
    main()
