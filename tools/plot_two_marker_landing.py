"""Plot a two-marker SITL landing from its ROS bag and PX4 ULog.

Run after sourcing ROS Humble and the workspace. The 3D path uses Gazebo
ground truth; marker errors use the detector pose selected by the PID.
"""

import argparse
import json
import math
from pathlib import Path
import site
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.append(site.getusersitepackages())
from pyulog import ULog


def marker_yaw_error(quaternion):
    x, y, z, w = quaternion
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm < 1e-8:
        return float('nan')
    x, y, z, w = (v / norm for v in quaternion)
    right_x = 1 - 2 * (y*y + z*z)
    right_y = 2 * (x*y + w*z)
    # Down camera optical -> body FLU: forward=-image y, left=-image x.
    return math.atan2(-right_y, right_x)


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    wanted = {'/uav/aruco/target_pose', '/uav/aruco/secondary_pose',
              '/uav/aruco/landing_state', '/uav/aruco/landing_status',
              '/fmu/out/vehicle_status_v1'}
    start_ns = None
    poses = {0: [], 1: []}
    states = []
    active = []
    px4_modes = []
    while reader.has_next():
        topic, raw, received_ns = reader.read_next()
        if start_ns is None:
            start_ns = received_ns
        if topic not in wanted:
            continue
        msg = deserialize_message(raw, get_message(types[topic]))
        t = (received_ns - start_ns) / 1e9
        if topic in ('/uav/aruco/target_pose', '/uav/aruco/secondary_pose'):
            marker_id = 0 if topic.endswith('target_pose') else 1
            p, q = msg.pose.position, msg.pose.orientation
            poses[marker_id].append((t, -p.y, -p.x,
                                     marker_yaw_error((q.x, q.y, q.z, q.w)),
                                     p.z))
        elif topic.endswith('landing_state'):
            if not states or states[-1][1] != msg.data:
                states.append((t, msg.data))
        elif topic.endswith('landing_status'):
            values = {entry.key: entry.value
                      for status in msg.status for entry in status.values}
            active.append((t, int(values.get('active_target_id', '0'))))
        else:
            mode = int(msg.nav_state)
            if not px4_modes or px4_modes[-1][1] != mode:
                px4_modes.append((t, mode))
    return ({key: np.asarray(value, dtype=float).reshape(-1, 5)
             for key, value in poses.items()}, states, active, px4_modes)


def event_time(events, value, after=-float('inf')):
    for t, event in events:
        if t > after and event == value:
            return t
    raise RuntimeError(f'Event {value!r} not present after {after:.2f}s')


def read_truth(path, bag_modes, bag_states):
    log = ULog(str(path), ['vehicle_local_position_groundtruth',
                           'vehicle_status', 'vehicle_land_detected'])
    origin = log.start_timestamp
    truth = log.get_dataset('vehicle_local_position_groundtruth').data
    truth_time = (truth['timestamp'].astype(float) - origin) / 1e6
    status = log.get_dataset('vehicle_status').data
    status_time = (status['timestamp'].astype(float) - origin) / 1e6
    changes = [(status_time[i], int(status['nav_state'][i]))
               for i in range(1, len(status_time))
               if status['nav_state'][i] != status['nav_state'][i - 1]]
    off_bag = event_time(bag_modes, 14)
    land_bag = event_time(bag_modes, 18, off_bag)
    off_log = event_time(changes, 14)
    land_log = event_time(changes, 18, off_log)
    scale = (land_log - off_log) / (land_bag - off_bag)
    to_log = lambda bag_time: off_log + (bag_time - off_bag) * scale
    # PID start: first non-idle state; `search` may be too brief to be
    # recorded when the marker is already visible at enable.
    start_bag = next((t for t, state in bag_states
                      if t > off_bag and state != 'idle'), None)
    if start_bag is None:
        raise RuntimeError('PID never left idle after Offboard')
    start_log = to_log(start_bag)
    # First stationary physical contact after PID starts, including flights
    # where the operator requests PX4 Land only after touchdown.
    contact = np.flatnonzero((truth_time > start_log)
                            & (truth['z'] >= -0.015)
                            & (np.abs(truth['vz']) < 0.05))
    if not len(contact):
        raise RuntimeError('No stationary first-contact sample in ULog')
    end_log = truth_time[contact[0]]
    selected = (truth_time >= start_log) & (truth_time <= end_log)
    return (truth, truth_time, selected, start_log, end_log, to_log,
            start_bag, land_bag)


def write_interactive(path, north, east, height, elapsed, events,
                      javascript_path):
    source = javascript_path.read_text(encoding='utf-8')
    marker = '* plotly.js'
    found = source.find(marker)
    if found < 0:
        raise RuntimeError('Previous standalone Plotly artifact is missing')
    script_start = source.rfind('<script', 0, found)
    js_start = source.find('>', script_start) + 1
    js_end = source.find('</script>', found)
    library = source[js_start:js_end]
    trajectory = {
        'type': 'scatter3d', 'mode': 'lines+markers',
        'x': north[::8].tolist(), 'y': east[::8].tolist(),
        'z': height[::8].tolist(),
        'text': [f'{x:.1f} s since PID start' for x in elapsed[::8]],
        'hovertemplate': 'N=%{x:.3f} m<br>E=%{y:.3f} m<br>Altitude=%{z:.3f} m<br>%{text}<extra></extra>',
        'marker': {'size': 2.5, 'color': elapsed[::8].tolist(),
                   'colorscale': 'Viridis',
                   'colorbar': {'title': 'Time (s)'}},
        'line': {'color': '#4575a5', 'width': 3}, 'name': 'Gazebo ground truth'}
    traces = [trajectory]
    for label, index, color, symbol in events:
        traces.append({'type': 'scatter3d', 'mode': 'markers',
                       'x': [float(north[index])], 'y': [float(east[index])],
                       'z': [float(height[index])], 'name': label,
                       'marker': {'size': 7, 'color': color, 'symbol': symbol}})
    layout = {'title': 'Two-marker SITL landing | first physical contact',
              'scene': {'xaxis': {'title': 'North (m)'},
                        'yaxis': {'title': 'East (m)'},
                        'zaxis': {'title': 'Altitude (m)'}},
              'margin': {'l': 0, 'r': 0, 't': 50, 'b': 0}}
    path.write_text('<!doctype html><meta charset="utf-8">'
                    '<div id="plot" style="width:100%;height:95vh"></div>'
                    '<script>' + library + '</script><script>'
                    'Plotly.newPlot("plot",' + json.dumps(traces) + ','
                    + json.dumps(layout) + ',{responsive:true});'
                    '</script>', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--ulog', type=Path, required=True)
    parser.add_argument('--output-prefix', type=Path, required=True)
    parser.add_argument('--latch-range-m', type=float, default=0.40,
                        help='Configured camera-to-ID1 latch gate for this flight')
    parser.add_argument('--plotly-source', type=Path, default=Path(
        'artifacts/gazebo_aruco_landing/'
        'pid_trajectory_20261205_160343_interactive.html'))
    args = parser.parse_args()
    poses, states, active, modes = read_bag(args.bag)
    truth, truth_time, selected, start_log, end_log, to_log, start_bag, land_bag = (
        read_truth(args.ulog, modes, states))
    switch_bag = event_time(active, 1, start_bag)
    # Visual ID1 handoff runs directly to PX4 Land in the current SITL
    # profile; older bags contain the blind-descent state instead.
    for state_name, label in (
            ('visual_final_descent', 'ID 1 XY/yaw latch'),
            ('blind_final_descent', 'Visual latch'),
            ('px4_land', 'ID 1 visual Land handoff'),
            ('abort', 'Abort / last visual tracking')):
        try:
            blind_bag = event_time(states, state_name, start_bag)
            latch_label = label
            break
        except RuntimeError:
            continue
    else:
        raise RuntimeError('No final-descent, Land, or abort event in bag')
    t = truth_time[selected] - start_log
    north = truth['x'][selected]
    east = truth['y'][selected]
    height = -truth['z'][selected]
    markers = [('PID start', 0, 'green', 'circle')]
    for label, bag_time, color, symbol in [
            ('Switch to ID 1', switch_bag, 'orange', 'diamond'),
            (latch_label, blind_bag, 'purple', 'square'),
            ('PX4 Land', land_bag, 'blue', 'circle')]:
        if to_log(bag_time) > end_log:
            continue
        i = int(np.argmin(abs(t - (to_log(bag_time) - start_log))))
        markers.append((label, i, color, symbol))
    markers.append(('First physical contact', len(t)-1, 'red', 'x'))
    prefix = args.output_prefix
    prefix.parent.mkdir(parents=True, exist_ok=True)
    figure = plt.figure(figsize=(10, 7.5))
    axis = figure.add_subplot(111, projection='3d')
    axis.plot(north, east, height, color='#4575a5', alpha=0.65)
    dots = axis.scatter(north[::8], east[::8], height[::8], c=t[::8],
                        cmap='viridis', s=7)
    for label, index, color, symbol in markers:
        axis.scatter([north[index]], [east[index]], [height[index]],
                     s=75, color=color, marker='X' if symbol == 'x' else 'o',
                     label=label, depthshade=False)
    axis.set(xlabel='North (m)', ylabel='East (m)',
             zlabel='Gazebo ground-truth altitude (m)',
             title='Two-marker landing | PID start to first contact')
    axis.view_init(elev=24, azim=-58)
    axis.legend(loc='upper left', fontsize=8)
    figure.colorbar(dots, ax=axis, shrink=0.65,
                    label='Seconds since PID start')
    figure.savefig(str(prefix) + '_trajectory_3d.png', dpi=180,
                   bbox_inches='tight')
    plt.close(figure)
    interactive_path = Path(str(prefix) + '_trajectory_3d.html')
    if args.plotly_source.is_file():
        write_interactive(interactive_path, north, east, height, t, markers,
                          args.plotly_source)
    else:
        print('Standalone interactive plot skipped: Plotly source HTML '
              f'not found at {args.plotly_source}')

    figure, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    scale = (to_log(land_bag) - start_log) / (land_bag - start_bag)
    contact_bag = start_bag + (end_log - start_log) / scale
    for marker_id, color in [(0, '#1f77b4'), (1, '#e67700')]:
        pose = poses[marker_id]
        mask = ((pose[:, 0] >= start_bag)
                & (pose[:, 0] < (switch_bag if marker_id == 0 else blind_bag))
                & ((pose[:, 0] < switch_bag) if marker_id == 0
                   else (pose[:, 0] >= switch_bag)))
        active_pose = pose[mask]
        if not len(active_pose):
            continue
        elapsed = active_pose[:, 0] - start_bag
        errors = (active_pose[:, 1], active_pose[:, 2],
                  np.degrees(active_pose[:, 3]),
                  np.hypot(active_pose[:, 1], active_pose[:, 2]))
        for axis, value in zip(axes, errors):
            axis.plot(elapsed, value, color=color, linewidth=1.1,
                      marker='.', markersize=2.5, label=f'ID {marker_id}')
        print(f'ID{marker_id}: samples={len(active_pose)} '
              f'horizontal_rmse_m={np.sqrt(np.mean(errors[3]**2)):.3f} '
              f'last_horizontal_m={errors[3][-1]:.3f} '
              f'last_yaw_deg={errors[2][-1]:.2f}')
    observed = poses[1][(poses[1][:, 0] >= blind_bag)
                        & (poses[1][:, 0] <= contact_bag)]
    if len(observed):
        observed_t = observed[:, 0] - start_bag
        observed_errors = (observed[:, 1], observed[:, 2],
                           np.degrees(observed[:, 3]),
                           np.hypot(observed[:, 1], observed[:, 2]))
        for axis, value in zip(axes, observed_errors):
            axis.plot(observed_t, value, color='#777777', linestyle=':',
                      linewidth=1.1, marker='.', markersize=2,
                      label='ID 1 observed after latch')
    for axis, label in zip(axes, ['Forward error (m)', 'Left error (m)',
                                  'Yaw error (deg)', 'Horizontal norm (m)']):
        axis.axhline(0, color='grey', linewidth=0.6)
        axis.axvline(switch_bag-start_bag, color='orange', linestyle='--',
                     alpha=0.7)
        axis.axvline(blind_bag-start_bag, color='purple', linestyle='--',
                     alpha=0.7)
        axis.axvline(contact_bag-start_bag, color='red', linestyle=':',
                     alpha=0.7)
        axis.set_ylabel(label)
        axis.grid(alpha=0.25)
    axes[0].legend(loc='upper right', fontsize=8)
    axes[-1].set_xlabel('Seconds since PID SEARCH')
    figure.suptitle('Marker offset | active ID 0/1, then observed ID 1')
    figure.tight_layout()
    figure.savefig(str(prefix) + '_marker_tracking_error.png', dpi=180)
    plt.close(figure)
    log = ULog(str(args.ulog), ['vehicle_local_position',
                                'trajectory_setpoint'])
    origin = log.start_timestamp
    scale = (to_log(land_bag) - start_log) / (land_bag - start_bag)
    to_elapsed = lambda bag_t: to_log(bag_t) - start_log
    figure, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    for marker_id, color, left, right in (
            (0, '#1f77b4', start_bag, switch_bag),
            (1, '#e67700', switch_bag, blind_bag)):
        pose = poses[marker_id]
        segment = pose[(pose[:, 0] >= left) & (pose[:, 0] <= right)]
        if len(segment):
            axes[0].plot(to_elapsed(segment[:, 0]), segment[:, 4],
                         color=color, label=f'Camera to ID {marker_id}')
    axes[0].axhline(args.latch_range_m, color='purple', linestyle=':',
                    label=f'SITL ID 1 latch gate ({args.latch_range_m:.2f} m)')
    for dataset_name, key, label, color, style in (
            ('vehicle_local_position', 'z', 'PX4 estimated altitude',
             '#2ca02c', '-'),
            ('trajectory_setpoint', 'position[2]', 'PX4 Z target',
             '#d62728', '--')):
        data = log.get_dataset(dataset_name).data
        seconds = (data['timestamp'].astype(float) - origin) / 1e6 - start_log
        mask = (seconds >= 0) & (seconds <= end_log - start_log)
        altitude = -data[key][mask].astype(float)
        finite = np.isfinite(altitude)
        axes[1].plot(seconds[mask][finite], altitude[finite],
                     color=color, linestyle=style, label=label)
    for axis in axes:
        axis.axvline(to_elapsed(switch_bag), color='orange', linestyle='--',
                     alpha=0.7)
        axis.axvline(to_elapsed(blind_bag), color='purple', linestyle='--',
                     alpha=0.7)
        axis.grid(alpha=0.25)
        axis.legend(loc='upper right')
    axes[0].set_ylabel('Camera–marker range (m)')
    axes[1].set_ylabel('PX4 local altitude (m)')
    axes[1].set_xlabel('Seconds since PID SEARCH (ULog clock)')
    figure.suptitle('Marker range and PX4 altitude | approximate bag/ULog alignment')
    figure.tight_layout()
    figure.savefig(str(prefix) + '_range_altitude.png', dpi=180)
    plt.close(figure)
    print(f'PID_search_bag_s={start_bag:.2f} switch_bag_s={switch_bag:.2f} '
          f'visual_latch_bag_s={blind_bag:.2f} first_contact_ulog_s={end_log:.2f} '
          f'trajectory_duration_s={t[-1]:.2f} '
          f'post_latch_id1_samples={len(observed)}')
    for path in (Path(str(prefix) + '_trajectory_3d.png'),
                 interactive_path,
                 Path(str(prefix) + '_marker_tracking_error.png'),
                 Path(str(prefix) + '_range_altitude.png')):
        if path.is_file():
            print(path)


if __name__ == '__main__':
    main()
