#!/usr/bin/env python3
"""Figures for the thesis chapter on landing on a moving UGV.

Reads the batch in ``artifacts/moving_platform/runs`` and the report in
``docs/results/006_moving_platform``; writes PNG files for LaTeX.

    PYTHONNOUSERSITE=1 /usr/bin/python3 tools/sitl_experiments/thesis_figures.py
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import shutil
import subprocess
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.image as mpimg  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / 'artifacts' / 'moving_platform' / 'runs'
RESULTS = ROOT / 'docs' / 'results' / '006_moving_platform'
UGV, CTRV, CV, NONE, UAV = '#444444', '#00b894', '#f47230', '#257de0', '#257de0'
REST_Z_M = 0.29          # x500 origin height when the legs rest on the deck
CROP = (280, 0, 720, 700)   # x0, y0, x1, y1 of the 960x720 chase view
ONBOARD_CROP = None

plt.rcParams.update({
    'font.size': 9, 'axes.labelsize': 9, 'axes.titlesize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.spines.top': False, 'axes.spines.right': False,
    'axes.grid': True, 'grid.color': '#e4e4e4', 'grid.linewidth': 0.7,
    'axes.axisbelow': True})


def comma(value, digits=1):
    return f'{value:.{digits}f}'.replace('.', ',')


def load_trial(name):
    directory = RUNS / name
    with (directory / 'timeseries.csv').open() as handle:
        rows = list(csv.DictReader(handle))
    data = {}
    for key in rows[0]:
        if key == 'state':
            data[key] = np.array([r[key] for r in rows])
        else:
            data[key] = np.array([float(r[key]) for r in rows])
    with (directory / 'events.csv').open() as handle:
        events = {}
        for row in csv.DictReader(handle):
            events.setdefault(row['event'], float(row['t']))
    return directory, data, events


def smooth(values, window):
    kernel = np.ones(window)
    valid = np.isfinite(values)
    total = np.convolve(np.where(valid, values, 0.0), kernel, 'same')
    count = np.convolve(valid.astype(float), kernel, 'same')
    with np.errstate(invalid='ignore', divide='ignore'):
        return np.where(count > 0, total / count, np.nan)


def derived(data):
    """Truth velocity of the UGV (ENU, smoothed 0.5 s) and trial offsets."""
    t = data['t']
    window = max(3, int(round(0.5 / float(np.median(np.diff(t))))))
    vx = smooth(np.gradient(data['ugv_x'], t), window)
    vy = smooth(np.gradient(data['ugv_y'], t), window)
    offset_e = float(np.median(data['e'] - data['uav_x']))
    offset_n = float(np.median(data['n'] - data['uav_y']))
    return {'vx': vx, 'vy': vy, 'off_e': offset_e, 'off_n': offset_n}


def run_time_axis(data, events):
    start = events['ugv_start']
    return data['t'] - start


def finish_axes(ax, events, start, show_labels=False):
    marks = [('landing_requested', '--', 'lệnh hạ'),
             ('follow_commit', ':', 'commit'),
             ('landed', '-', 'đã hạ')]
    for key, style, label in marks:
        if key in events:
            ax.axvline(events[key] - start, color='#8a8a8a', linestyle=style,
                       linewidth=0.9)
            if show_labels:
                ax.text(events[key] - start - 0.15, 1.02, label,
                        transform=ax.get_xaxis_transform(), ha='right',
                        va='bottom', fontsize=7, color='#555555')


# --------------------------------------------------------------------------
def figure_paths(out):
    side, radius = 4.0, 4.0
    fig, axes = plt.subplots(1, 2, figsize=(6.3, 3.2),
                             gridspec_kw={'width_ratios': [1, 0.9]})
    ax = axes[0]
    ax.plot([0, 12], [0, 0], color=UGV, linewidth=5, alpha=0.45,
            solid_capstyle='round')
    ax.annotate('', xy=(12.5, 0), xytext=(8, 0),
                arrowprops={'arrowstyle': '->', 'color': UGV, 'lw': 1.4})
    ax.scatter([0], [0], color=UGV, s=30, zorder=3)
    ax.text(0, 0.55, 'điểm xuất phát', fontsize=8, ha='left')
    ax.set_xlim(-1, 13.5)
    ax.set_ylim(-3, 3)
    ax.set_xlabel('Đông (m)')
    ax.set_ylabel('Bắc (m)')
    ax.set_title('(a) Đi thẳng (straight)')
    ax.set_aspect('equal')
    ax = axes[1]
    pts, heading, x, y = [(0.0, 0.0)], 0.0, 0.0, 0.0
    for _ in range(4):
        x += side * math.cos(heading)
        y += side * math.sin(heading)
        pts.append((x, y))
        # quarter circle to the left
        cx = x - radius * math.sin(heading)
        cy = y + radius * math.cos(heading)
        for a in np.linspace(0, math.pi / 2, 30)[1:]:
            ang = heading - math.pi / 2 + a
            pts.append((cx + radius * math.cos(ang), cy + radius * math.sin(ang)))
        heading += math.pi / 2
        x, y = pts[-1]
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=UGV, linewidth=5, alpha=0.45, solid_capstyle='round')
    ax.annotate('', xy=(4.0, 0.0), xytext=(2.0, 0.0),
                arrowprops={'arrowstyle': '->', 'color': UGV, 'lw': 1.4})
    ax.scatter([0], [0], color=UGV, s=30, zorder=3)
    ax.text(0.3, -1.1, 'điểm xuất phát', fontsize=8)
    ax.text(2.0, 0.5, '4 m', fontsize=8, ha='center')
    ax.text(5.6, 2.2, 'R = 4 m', fontsize=8)
    ax.set_xlim(-5, 9.5)
    ax.set_ylim(-2, 13)
    ax.set_xlabel('Đông (m)')
    ax.set_title('(b) Vòng có góc (loop)')
    ax.set_aspect('equal')
    fig.tight_layout()
    fig.savefig(out / '05-duong-chay-ugv.png', dpi=220)
    plt.close(fig)


# --------------------------------------------------------------------------
def grab_frame(video, t, destination, crop=None):
    command = ['ffmpeg', '-v', 'error', '-y', '-ss', f'{t:.3f}', '-i',
               str(video), '-frames:v', '1']
    if crop:
        x0, y0, x1, y1 = crop
        command += ['-vf', f'crop={x1 - x0}:{y1 - y0}:{x0}:{y0}']
    subprocess.run(command + [str(destination)], check=True)
    return mpimg.imread(destination)


def filmstrip(name, out_name, out, video='chase.mp4', columns=4, count=12,
              crop=CROP, lead=0.6, tail=0.2, height_label=True, size=None):
    directory, data, events = load_trial(name)
    t0 = events['landing_requested'] - lead
    t1 = events['landed'] + tail
    times = np.linspace(t0, t1, count)
    rows = math.ceil(count / columns)
    with tempfile.TemporaryDirectory() as tmp:
        frames = [grab_frame(directory / video, t, Path(tmp) / f'{i}.png',
                             crop) for i, t in enumerate(times)]
    aspect = frames[0].shape[0] / frames[0].shape[1]
    width = size[0] if size else 6.3
    tile = width / columns
    fig, axes = plt.subplots(rows, columns,
                             figsize=(width, rows * tile * aspect + 0.05))
    axes = np.atleast_2d(axes)
    for index, ax in enumerate(axes.flat):
        ax.axis('off')
        if index >= len(frames):
            continue
        ax.imshow(frames[index])
        t = times[index]
        h = np.interp(t, data['t'], data['uav_z']) - REST_Z_M
        label = f'{index + 1}. t = {comma(t - events["landing_requested"])} s'
        if height_label:
            label += f'\nh = {comma(max(h, 0.0), 2)} m'
        ax.text(0.03, 0.97, label, transform=ax.transAxes, va='top',
                fontsize=6.5, color='black',
                bbox={'facecolor': 'white', 'alpha': 0.75, 'pad': 1.5,
                      'edgecolor': 'none'})
    fig.subplots_adjust(left=0, right=1, top=1, bottom=0, wspace=0.02,
                        hspace=0.02)
    fig.savefig(out / out_name, dpi=230)
    plt.close(fig)


# --------------------------------------------------------------------------
def grid(scenarios, speeds, out_name, out, filter_name='ctrv'):
    fig, axes = plt.subplots(3, len(scenarios), figsize=(6.5, 6.4))
    handles = None
    for col, scenario in enumerate(scenarios):
        _, data, events = load_trial(f'{scenario}_{filter_name}_01')
        d = derived(data)
        start = events['ugv_start']
        t = data['t'] - start
        keep = (data['t'] >= start) & (data['t'] <= events['landed'] + 1.0)
        speed_true = np.hypot(d['vx'], d['vy'])
        speed_est = np.hypot(data['est_ve'], data['est_vn'])
        speed_uav = np.hypot(smooth(data['ve'], 5), smooth(data['vn'], 5))
        error = np.hypot(data['uav_x'] - data['ugv_x'],
                         data['uav_y'] - data['ugv_y']) * 100
        height = data['uav_z'] - REST_Z_M
        ax = axes[0, col]
        a = ax.plot(t[keep], speed_true[keep], color=UGV, linewidth=2.4,
                    label='UGV thực')[0]
        b = ax.plot(t[keep], speed_est[keep], color=CTRV, linewidth=1.2,
                    label='Bộ lọc ước lượng')[0]
        c = ax.plot(t[keep], speed_uav[keep], color=UAV, linewidth=1.2,
                    label='Drone')[0]
        handles = [a, b, c]
        ax.set_ylim(0, speeds[col] * 1.5)
        ax.set_title(f'{comma(speeds[col])} m/s')
        if col == 0:
            ax.set_ylabel('Tốc độ (m/s)')
        finish_axes(ax, events, start)
        ax = axes[1, col]
        ax.plot(t[keep], error[keep], color=UAV, linewidth=1.3)
        ax.set_ylim(0, 60)
        if col == 0:
            ax.set_ylabel('Lệch ngang (cm)')
        finish_axes(ax, events, start)
        ax = axes[2, col]
        ax.plot(t[keep], height[keep], color=UAV, linewidth=1.3)
        ax.set_ylim(0, 3.0)
        ax.set_xlabel('Thời gian từ lúc UGV chạy (s)')
        if col == 0:
            ax.set_ylabel('Độ cao so với sàn (m)')
        finish_axes(ax, events, start)
        for row in (0, 1):
            axes[row, col].tick_params(labelbottom=False)
        if col:
            for row in (1, 2):
                axes[row, col].tick_params(labelleft=False)
    fig.legend(handles=handles, loc='upper center', ncol=3, frameon=False,
               bbox_to_anchor=(0.5, 1.0))
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(out / out_name, dpi=220)
    plt.close(fig)


# --------------------------------------------------------------------------
def figure_cv_vs_ctrv(scenario, out_name, out):
    fig = plt.figure(figsize=(8.4, 4.9))
    spec = fig.add_gridspec(3, 2, width_ratios=[1.35, 1.0])
    ax_map = fig.add_subplot(spec[:, 0])
    ax_pos = fig.add_subplot(spec[0, 1])
    ax_vel = fig.add_subplot(spec[1, 1], sharex=ax_pos)
    ax_err = fig.add_subplot(spec[2, 1], sharex=ax_pos)
    ugv_drawn = False
    for name, colour, label in (('cv', CV, 'KF (CV)'),
                                ('ctrv', CTRV, 'EKF (CTRV)')):
        _, data, events = load_trial(f'{scenario}_{name}_01')
        d = derived(data)
        start = events['ugv_start']
        err_all = np.hypot(data['uav_x'] - data['ugv_x'],
                           data['uav_y'] - data['ugv_y'])
        lost = np.where((err_all > 0.8) & (data['t'] > start))[0]
        stop = (data['t'][lost[0]] + 1.5 if len(lost)
                else events.get('landed', data['t'][-1]) + 1.0)
        keep = (data['t'] >= start) & (data['t'] <= stop)
        t = (data['t'] - start)[keep]
        if not ugv_drawn:
            ax_map.plot(data['ugv_x'][keep], data['ugv_y'][keep], color=UGV,
                        linewidth=5, alpha=0.4, label='UGV',
                        solid_capstyle='round')
            ugv_drawn = True
        ax_map.plot(data['uav_x'][keep], data['uav_y'][keep], color=colour,
                    linewidth=1.4, label=f'Drone, {label}')
        ax_map.scatter(data['uav_x'][keep][-1], data['uav_y'][keep][-1],
                       color=colour, marker='X', s=40, zorder=4)
        pos_err = np.hypot(data['est_e'] - d['off_e'] - data['ugv_x'],
                           data['est_n'] - d['off_n'] - data['ugv_y']) * 100
        vel_err = np.hypot(data['est_ve'] - d['vx'],
                           data['est_vn'] - d['vy']) * 100
        err = np.hypot(data['uav_x'] - data['ugv_x'],
                       data['uav_y'] - data['ugv_y']) * 100
        ax_pos.plot(t, pos_err[keep], color=colour, linewidth=1.2, label=label)
        ax_vel.plot(t, vel_err[keep], color=colour, linewidth=1.2)
        ax_err.plot(t, err[keep], color=colour, linewidth=1.2)
    ax_map.set_aspect('equal')
    ax_map.set_xlim(-8, 10.5)
    ax_map.set_ylim(-1.5, 13.5)
    ax_map.set_anchor('C')
    ax_map.set_xlabel('Đông (m)')
    ax_map.set_ylabel('Bắc (m)')
    ax_map.set_title('(a) Quỹ đạo')
    ax_map.legend(frameon=False, loc='lower left', fontsize=7)
    ax_pos.set_ylabel('Sai số vị trí\nbộ lọc (cm)')
    ax_pos.set_title('(b) Bộ lọc so với UGV thực')
    ax_vel.set_ylabel('Sai số vận tốc\nbộ lọc (cm/s)')
    ax_err.set_ylabel('Lệch ngang\ndrone (cm)')
    ax_err.set_xlabel('Thời gian từ lúc UGV chạy (s)')
    ax_pos.legend(frameon=False, loc='upper left')
    for ax in (ax_pos, ax_vel):
        ax.tick_params(labelbottom=False)
    for ax, top in ((ax_pos, 100), (ax_vel, 100), (ax_err, 120)):
        ax.set_ylim(0, top)
    fig.tight_layout()
    fig.savefig(out / out_name, dpi=220)
    plt.close(fig)


# --------------------------------------------------------------------------
def copy_report_figures(out):
    names = {
        'fig1_ti_le_thanh_cong.png': '05-ti-le-thanh-cong.png',
        'fig2_sai_so_bam.png': '05-sai-so-bam.png',
        'fig3_lech_khi_cham.png': '05-lech-khi-cham.png',
        'fig4_diem_cham_tren_san.png': '05-diem-cham-tren-san.png',
        'fig5_du_doan_khi_mat_marker.png': '05-du-doan-khi-mat-marker.png',
        'fig6_quy_dao.png': '05-quy-dao-ba-bo-loc.png'}
    for source, target in names.items():
        shutil.copy(RESULTS / source, out / target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'report_thesis2' / 'images' / 'ugv_moving')
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    figure_paths(out)
    filmstrip('line10_ctrv_01', '05-gazebo-ha-canh-thang-1m.png', out)
    filmstrip('../figure_runs/turn15_ctrv_01', '05-gazebo-ha-canh-re-1m5.png', out)
    filmstrip('../figure_runs/turn15_ctrv_01', '05-camera-duoi-re-1m5.png', out,
              video='onboard.mp4', columns=4, count=8, crop=None,
              lead=0.6, tail=0.1)
    grid(['line05', 'line10', 'line15'], [0.5, 1.0, 1.5],
         '05-bam-thang-ctrv.png', out)
    grid(['turn05', 'turn10', 'turn15'], [0.5, 1.0, 1.5],
         '05-bam-re-ctrv.png', out)
    figure_cv_vs_ctrv('turn15', '05-cv-ctrv-re-1m5.png', out)
    copy_report_figures(out)
    print('written to', out)


if __name__ == '__main__':
    main()
