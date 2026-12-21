#!/usr/bin/env python3
"""Plot a CSV written by record_live.py: velocity, trajectory, tracking error.

    ./uavcup sim-moving-plot artifacts/moving_platform/live/live_XXXXXX.csv

Writes three PNG files next to the CSV (prefix = CSV name).
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

UGV, EST, UAV = '#444444', '#00b894', '#257de0'
STATE_VI = {
    'search': 'tìm', 'tracking': 'bám', 'coasting': 'dự đoán',
    'reacquire': 'tìm lại', 'approach': 'hạ', 'commit': 'commit',
    'touchdown': 'chạm', 'landed': 'đã hạ', 'unknown': '?'}


def load(path):
    with path.open() as handle:
        header = handle.readline().strip().split(',')
        rows = [line.rstrip('\n').split(',') for line in handle]
    data = {}
    for i, name in enumerate(header):
        column = [row[i] for row in rows]
        data[name] = (np.array(column) if name == 'state'
                      else np.array(column, dtype=float))
    return data


def smooth(values, window):
    """Centered moving average that ignores NaN."""
    valid = np.isfinite(values)
    filled = np.where(valid, values, 0.0)
    kernel = np.ones(window)
    total = np.convolve(filled, kernel, 'same')
    count = np.convolve(valid.astype(float), kernel, 'same')
    with np.errstate(invalid='ignore', divide='ignore'):
        return np.where(count > 0, total / count, np.nan)


def style(ax):
    ax.grid(True, color='#e4e4e4', linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)


def long_runs(t, state, min_s=0.8):
    """(start index, end index, name) of state runs lasting >= min_s.

    The follower flips between tracking and coasting for a few frames when the
    detector misses a frame; those blips are left out of the plots.
    """
    runs, start = [], 0
    for i in range(1, len(state) + 1):
        if i == len(state) or state[i] != state[start]:
            if t[i - 1] - t[start] >= min_s:
                runs.append((start, i - 1, str(state[start])))
            start = i
    return runs


def mark_states(ax, t, state, label=True):
    previous, shown = None, 0
    for start, _, name in long_runs(t, state):
        if previous is not None and name != previous:
            ax.axvline(t[start], color='#999999', linestyle='--',
                       linewidth=0.8)
        if label and name != previous:
            # Stagger the labels so that neighbours do not overlap.
            ax.text(t[start] + 0.2, 0.97 - 0.08 * (shown % 2),
                    STATE_VI.get(name, name), va='top', fontsize=8,
                    color='#555555', transform=ax.get_xaxis_transform())
            shown += 1
        previous = name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    args = parser.parse_args()
    d = load(args.csv)
    t = d['t'] - d['t'][0]
    dt = float(np.median(np.diff(t)))
    window = max(3, int(round(0.5 / dt)))

    # Gazebo ground truth is ENU; PX4 and the filter are NED.
    ugv_vx = smooth(np.gradient(d['ugv_x'], t), window)
    ugv_vy = smooth(np.gradient(d['ugv_y'], t), window)
    uav_vx, uav_vy = smooth(d['ve'], 5), smooth(d['vn'], 5)
    est_vx, est_vy = d['est_ve'], d['est_vn']
    ugv_speed = np.hypot(ugv_vx, ugv_vy)
    est_speed = np.hypot(est_vx, est_vy)
    uav_speed = np.hypot(uav_vx, uav_vy)
    state = d['state']
    follow = np.isin(state, ['tracking', 'coasting', 'reacquire', 'search'])
    prefix = args.csv.with_suffix('')

    # 1. Velocity ----------------------------------------------------------
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for ax, (name, u, e, v) in zip(axes, [
            ('Tốc độ (m/s)', ugv_speed, est_speed, uav_speed),
            ('Vận tốc hướng Đông (m/s)', ugv_vx, est_vx, uav_vx),
            ('Vận tốc hướng Bắc (m/s)', ugv_vy, est_vy, uav_vy)]):
        ax.plot(t, u, color=UGV, linewidth=2.6, label='UGV thực (Gazebo)')
        ax.plot(t, e, color=EST, linewidth=1.6, label='Bộ lọc ước lượng')
        ax.plot(t, v, color=UAV, linewidth=1.4, label='Drone (PX4)')
        ax.set_ylabel(name)
        style(ax)
    mark_states(axes[0], t, state)
    axes[0].legend(ncol=3, loc='lower center', bbox_to_anchor=(0.5, 1.02),
                   frameon=False)
    axes[-1].set_xlabel('Thời gian (s)')
    fig.tight_layout()
    fig.savefig(f'{prefix}_van_toc.png', dpi=170)

    # 2. Trajectory --------------------------------------------------------
    fig, ax = plt.subplots(figsize=(7.5, 7.5))
    ax.plot(d['ugv_x'], d['ugv_y'], color=UGV, linewidth=6, alpha=0.45,
            solid_capstyle='round', label='UGV')
    ax.plot(d['uav_x'], d['uav_y'], color=UAV, linewidth=1.8, label='Drone')
    ax.scatter(d['ugv_x'][0], d['ugv_y'][0], color=UGV, s=45, zorder=3)
    ax.scatter(d['uav_x'][0], d['uav_y'][0], color=UAV, s=45, zorder=3)
    ax.annotate('bắt đầu', (d['uav_x'][0], d['uav_y'][0]),
                textcoords='offset points', xytext=(8, 8), fontsize=9)
    ax.scatter(d['uav_x'][-1], d['uav_y'][-1], marker='X', color='#111111',
               s=70, zorder=4, label='Drone, cuối')
    ax.set_xlabel('Đông (m)')
    ax.set_ylabel('Bắc (m)')
    ax.set_aspect('equal', adjustable='datalim')
    style(ax)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(f'{prefix}_quy_dao.png', dpi=170)

    # 3. Tracking error ----------------------------------------------------
    err = np.hypot(d['uav_x'] - d['ugv_x'], d['uav_y'] - d['ugv_y']) * 100
    # PX4 local origin = takeoff point; its offset to the Gazebo world is the
    # median difference between PX4 position and Gazebo truth of the drone.
    offset_e = float(np.median(d['e'] - d['uav_x']))
    offset_n = float(np.median(d['n'] - d['uav_y']))
    est_err = np.hypot(d['est_e'] - offset_e - d['ugv_x'],
                       d['est_n'] - offset_n - d['ugv_y']) * 100
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    axes[0].plot(t, err, color=UAV, linewidth=1.6)
    axes[0].set_ylabel('Lệch ngang drone – UGV (cm)')
    axes[1].plot(t, est_err, color=EST, linewidth=1.6)
    axes[1].set_ylabel('Sai số vị trí bộ lọc (cm)')
    axes[2].plot(t, d['uav_z'], color=UAV, linewidth=1.6)
    axes[2].set_ylabel('Độ cao drone (m)')
    axes[2].set_xlabel('Thời gian (s)')
    for ax in axes:
        style(ax)
    axes[0].set_ylim(0, max(30, float(np.nanpercentile(err, 99)) * 1.2))
    mark_states(axes[0], t, state)
    for ax in axes[1:]:
        mark_states(ax, t, state, label=False)
    fig.tight_layout()
    fig.savefig(f'{prefix}_sai_so_bam.png', dpi=170)

    # Numbers for the caption -------------------------------------------
    def rms(values):
        values = values[np.isfinite(values)]
        return float(np.sqrt(np.mean(values ** 2))) if len(values) else math.nan

    print(f'thời lượng {t[-1]:.1f} s, {len(t)} mẫu')
    print(f'tốc độ UGV trung vị {np.nanmedian(ugv_speed[follow]):.2f} m/s')
    print(f'RMSE lệch ngang khi bám: {rms(err[follow]):.1f} cm '
          f'(lớn nhất {np.nanmax(err[follow]):.1f} cm)')
    print(f'RMSE sai số vận tốc bộ lọc: '
          f'{rms((est_speed - ugv_speed)[follow]) * 100:.1f} cm/s')
    print(f'RMSE sai số vị trí bộ lọc: {rms(est_err[follow]):.1f} cm')
    for name in dict.fromkeys(state):
        print(f'  {name}: {np.sum(state == name) * dt:.1f} s')


if __name__ == '__main__':
    main()
