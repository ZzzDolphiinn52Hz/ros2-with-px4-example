#!/usr/bin/env python3
"""Plot touchdown evidence from PX4 SITL ULogs of single-marker landings.

For each ULog this writes ``single_marker_<ulog>_touchdown.png`` (altitude,
vertical speed vs command, IMU vertical acceleration, PX4 land-detector flags)
and prints a metrics table. Time is seconds since the Offboard transition,
matching ``landing_height_modes_*.png``. Requires ``pyulog`` and matplotlib.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from pyulog import ULog  # noqa: E402

GRAVITY = 9.80665
CONTACT_ALT_M = 0.03
NAV_OFFBOARD = 14
NAV_LAND = 18


def load(path):
    log = ULog(str(path))
    data = {item.name: item.data for item in log.data_list}
    start = log.start_timestamp
    return data, start


def seconds(data, name, start):
    return (data[name]['timestamp'] - start) / 1e6


def mode_segments(data, start):
    status = data['vehicle_status']
    t = seconds(data, 'vehicle_status', start)
    nav = status['nav_state']
    arm = status['arming_state']
    changes = [(t[0], int(nav[0]))]
    for i in range(1, len(t)):
        if nav[i] != nav[i - 1]:
            changes.append((float(t[i]), int(nav[i])))
    armed = np.where(arm == 2)[0]
    return changes, (float(t[armed[0]]), float(t[armed[-1]])) if len(armed) else (0.0, float(t[-1]))


def analyse(path):
    data, start = load(path)
    changes, _ = mode_segments(data, start)
    offboard = [t for t, nav in changes if nav == NAV_OFFBOARD]
    if not offboard:
        raise SystemExit(f'{path}: no Offboard transition')
    t_off = offboard[0]

    gt = data['vehicle_local_position_groundtruth']
    gt_t = seconds(data, 'vehicle_local_position_groundtruth', start)
    alt = -gt['z']
    vz_down = gt['vz']

    imu = data['sensor_combined']
    imu_t = seconds(data, 'sensor_combined', start)
    acc_z = imu['accelerometer_m_s2[2]']

    sp = data['vehicle_local_position_setpoint']
    sp_t = seconds(data, 'vehicle_local_position_setpoint', start)
    sp_vz = sp['vz']

    land = data['vehicle_land_detected']
    land_t = seconds(data, 'vehicle_land_detected', start)

    est = data['vehicle_local_position']
    est_t = seconds(data, 'vehicle_local_position', start)

    last_offboard = max([t for t, nav in changes if nav != NAV_OFFBOARD and t > t_off] or [gt_t[-1]])
    contacts = []
    for i in range(1, len(gt_t)):
        if gt_t[i] < t_off or gt_t[i] > gt_t[-1]:
            continue
        if alt[i] < CONTACT_ALT_M <= alt[i - 1]:
            before = (gt_t >= gt_t[i] - 0.5) & (gt_t < gt_t[i])
            window = (imu_t >= gt_t[i] - 0.1) & (imu_t <= gt_t[i] + 0.5)
            speed = float(np.max(vz_down[before])) if before.any() else float('nan')
            peak = float(np.max(np.abs(acc_z[window])))
            after = (gt_t > gt_t[i]) & (gt_t <= gt_t[i] + 10.0)
            rebound = float(np.max(alt[after])) if after.any() else float('nan')
            mode = next((nav for t, nav in reversed(changes) if t <= gt_t[i]), -1)
            contacts.append({
                't_since_offboard_s': round(float(gt_t[i] - t_off), 2),
                'mode': 'Offboard' if mode == NAV_OFFBOARD else (
                    'Land' if mode == NAV_LAND else f'nav{mode}'),
                'touchdown_speed_m_s': round(speed, 3),
                'peak_accel_m_s2': round(peak, 2),
                'peak_accel_g': round(peak / GRAVITY, 2),
                'rebound_alt_10s_m': round(rebound, 3),
            })
    landed_idx = np.where(land['landed'] == 1)[0]
    landed_after = [float(land_t[i]) for i in landed_idx
                    if t_off < land_t[i] <= gt_t[-1] + 5.0]
    first_contact_abs = (contacts[0]['t_since_offboard_s'] + t_off) if contacts else None
    return {
        'gt_xy': (gt['x'], gt['y'], gt_t, gt['vx'], gt['vy']),
        'data': (gt_t, alt, vz_down, imu_t, acc_z, sp_t, sp_vz, land_t, land, est_t, est),
        'changes': changes, 't_off': t_off, 'contacts': contacts,
        'landed_s': (landed_after[0] - t_off) if landed_after else None,
        'first_contact_to_landed_s': (
            landed_after[0] - first_contact_abs if landed_after and first_contact_abs else None),
        'max_command_down_m_s': float(np.nanmax(sp_vz[sp_t > t_off])),
        'end_s': float(gt_t[-1] - t_off),
    }


def plot(path, result, out_dir):
    (gt_t, alt, vz_down, imu_t, acc_z, sp_t, sp_vz, land_t, land, est_t, est) = result['data']
    t_off = result['t_off']
    figure, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    x = lambda values: values - t_off  # noqa: E731

    axes[0].plot(x(gt_t), alt, color='#1f77b4', label='Gazebo ground-truth altitude')
    axes[0].plot(x(est_t), -est['z'], color='#2ca02c', linewidth=1,
                 label='PX4 estimated altitude')
    axes[0].set(ylabel='Altitude (m)')
    axes[1].plot(x(gt_t), vz_down, color='#1f77b4', label='Ground-truth descent speed')
    nav_at = np.array([next((nav for t, nav in reversed(result['changes']) if t <= ts), -1)
                       for ts in sp_t])
    mask = (sp_t > t_off) & (nav_at == NAV_OFFBOARD)
    axes[1].plot(x(sp_t[mask]), sp_vz[mask], color='#d62728', linestyle='--',
                 linewidth=1, label='PX4 velocity setpoint (Z, Offboard)')
    axes[1].axhline(0, color='gray', linewidth=0.8)
    axes[1].set(ylabel='Descent speed (m/s)', ylim=(-0.3, 0.8))
    axes[2].plot(x(imu_t), acc_z, color='#ff7f0e', linewidth=0.7, label='IMU body Z accel')
    axes[2].axhline(-GRAVITY, color='gray', linestyle=':', linewidth=1, label='Hover (-g)')
    axes[2].set(ylabel='Accel Z (m/s$^2$)')
    window = (land_t >= t_off - 5.0) & (land_t <= result['end_s'] + t_off + 5.0)
    land_t = land_t[window]
    land = {key: land[key][window] for key in ('ground_contact', 'maybe_landed', 'landed')}
    offsets = {'ground_contact': 0.0, 'maybe_landed': 1.5, 'landed': 3.0}
    colors = {'ground_contact': '#2ca02c', 'maybe_landed': '#ff7f0e', 'landed': '#d62728'}
    for name, offset in offsets.items():
        axes[3].step(x(land_t), land[name].astype(int) + offset, where='post', color=colors[name])
    axes[3].set(ylabel='PX4 land detector', ylim=(-0.3, 4.3))
    axes[3].set_yticks([0.5, 2.0, 3.5])
    axes[3].set_yticklabels(['ground_contact', 'maybe_landed', 'landed'], fontsize=8)
    axes[3].set_xlabel('Seconds since Offboard transition')

    for axis in axes:
        axis.grid(alpha=0.3)
        if axis is not axes[3]:
            axis.legend(loc='upper right', fontsize=8)
        for t, nav in result['changes']:
            if t >= t_off and nav in (NAV_OFFBOARD, NAV_LAND, 2):
                axis.axvline(t - t_off, color='purple', linestyle='--', alpha=0.4, linewidth=1)
        for contact in result['contacts']:
            axis.axvline(contact['t_since_offboard_s'], color='red', linestyle=':', linewidth=1.3)
    for t, nav in result['changes']:
        if t > t_off and nav in (NAV_LAND, 2):
            axes[0].text(t - t_off, axes[0].get_ylim()[1], f' nav={nav}', rotation=90,
                         va='top', fontsize=7, color='purple')
    axes[0].set_xlim(left=-2, right=result['end_s'] + 2)
    figure.suptitle(f'Single 25 cm marker landing | ULog {path.stem} | contact (red dotted)')
    figure.tight_layout()
    out = out_dir / f'single_marker_{path.stem}_touchdown.png'
    figure.savefig(out, dpi=180)
    plt.close(figure)
    return out


def plot_trajectory_3d(results, out_dir, phase_heights=(1.5, 0.3)):
    """3D ground-truth paths from Offboard start to first ground contact."""
    figure = plt.figure(figsize=(8, 9))
    axis = figure.add_subplot(111, projection='3d')
    colors = ['#1f77b4', '#d62728', '#2ca02c', '#9467bd', '#8c564b']
    contacts = []
    paths = []
    for result in results.values():
        x, y, t, vx, vy = result['gt_xy']
        gt_alt = result['data'][1]
        first = result['contacts'][0]['t_since_offboard_s'] + result['t_off']
        moving = np.where((t > result['t_off'] + 3.0) & (np.hypot(vx, vy) > 0.15))[0]
        begin = t[moving[0]] - 1.0 if len(moving) else result['t_off']
        mask = (t >= begin) & (t <= first)
        paths.append((x[mask], y[mask], gt_alt[mask]))
        contacts.append((x[mask][-1], y[mask][-1]))
    ref = np.mean(np.array(contacts), axis=0)
    xs = np.concatenate([p[0] for p in paths] + [[ref[0]]])
    ys = np.concatenate([p[1] for p in paths] + [[ref[1]]])
    x0, x1 = xs.min() - 0.1, xs.max() + 0.1
    y0, y1 = ys.min() - 0.1, ys.max() + 0.1
    top = max(p[2].max() for p in paths) + 0.2
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
    for height, color in ((top, '#7b2fdb'), (phase_heights[0], '#17c3b2'), (phase_heights[1], '#ff4fd8')):
        axis.plot([c[0] for c in corners], [c[1] for c in corners], [height] * 5,
                  linestyle='--', color=color, linewidth=1.2)
    for index, (name, (px, py, pz)) in enumerate(zip(results, paths)):
        color = colors[index % len(colors)]
        axis.plot(px, py, pz, linestyle='-.', linewidth=2.2, color=color, label=f'Run {index + 1} (ULog {name})')
        axis.scatter(px[0], py[0], pz[0], s=60, color=color, edgecolors='black', zorder=5)
    axis.scatter(ref[0], ref[1], 0.0, s=80, color='red', marker='o', zorder=6, label='Reference point')
    axis.text(ref[0], ref[1], 0.05, ' Reference point', color='red')
    for index, (px, py, pz) in enumerate(paths):
        axis.text(px[0], py[0], pz[0] + 0.12, 'Start', color=colors[index % len(colors)], fontsize=8)
    phase_mid = ((top + phase_heights[0]) / 2, (phase_heights[0] + phase_heights[1]) / 2,
                 phase_heights[1] / 2)
    for number, height in enumerate(phase_mid, start=1):
        axis.text(x1 + 0.05, y1, height, f'Phase {number}', fontsize=10)
    axis.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)', zlim=(0, top + 0.3))
    axis.set_box_aspect((x1 - x0, y1 - y0, 2.2))
    axis.view_init(elev=18, azim=-58)
    axis.legend(loc='upper left', fontsize=8)
    figure.suptitle('Single 25 cm marker landing | ground-truth trajectories')
    out = out_dir / 'single_marker_trajectory_3d.png'
    figure.tight_layout()
    figure.savefig(out, dpi=180)
    plt.close(figure)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ulogs', nargs='+', type=Path)
    parser.add_argument('--out-dir', type=Path, default=Path('artifacts/gazebo_aruco_landing'))
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    summary = {}
    results = {}
    for path in args.ulogs:
        result = analyse(path)
        results[path.stem] = result
        out = plot(path, result, args.out_dir)
        summary[path.stem] = {k: v for k, v in result.items() if k not in ('data', 'changes', 't_off', 'gt_xy')}
        print(out)
    print(plot_trajectory_3d(results, args.out_dir))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
