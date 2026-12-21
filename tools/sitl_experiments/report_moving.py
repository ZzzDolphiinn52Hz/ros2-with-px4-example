#!/usr/bin/env python3
"""Turn the recorded moving-UGV trials into report tables and figures.

Reads ``<runs>/<scenario>_<filter>_<n>/`` as written by ``run_moving.py`` and
writes CSV/Markdown tables, PNG figures, representative snapshots and (with
``--clips``) side-by-side videos. Every number is from PX4/Gazebo SITL.

The dropout figure is an offline replay: the recorded detections are fed to
each filter up to a chosen instant, detections are then withheld, and the
filter's prediction is compared with Gazebo ground truth.

Run it through ``./uavcup sim-moving-report``.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import shutil
import subprocess

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
import numpy as np  # noqa: E402
from px4_uavcup_control.landing.target_estimator import TargetTracker  # noqa: E402

WORKSPACE = Path(__file__).resolve().parents[2]
SCENARIOS = ['static', 'line05', 'line10', 'line15', 'turn05', 'turn10', 'turn15']
SCENARIO_LABELS = {
    'static': 'Đứng yên',
    'line05': 'Thẳng\n0,5 m/s', 'line10': 'Thẳng\n1,0 m/s',
    'line15': 'Thẳng\n1,5 m/s',
    'turn05': 'Rẽ\n0,5 m/s', 'turn10': 'Rẽ\n1,0 m/s', 'turn15': 'Rẽ\n1,5 m/s',
}
FILTERS = ['none', 'cv', 'ctrv']
FILTER_LABELS = {
    'none': 'Không lọc', 'cv': 'KF vận tốc không đổi', 'ctrv': 'EKF rẽ (CTRV)'}
# Fixed hue per filter in every figure.
COLORS = {'none': '#257de0', 'cv': '#f47230', 'ctrv': '#00b894'}
INK, MUTED, GRID = '#191919', '#666666', '#e6e6e6'
DROPOUTS_S = [0.25, 0.5, 1.0, 1.5, 2.0]

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 10, 'text.color': INK,
    'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': MUTED,
    'xtick.color': MUTED, 'ytick.color': MUTED,
    'axes.spines.top': False, 'axes.spines.right': False,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
    'axes.axisbelow': True, 'savefig.dpi': 180, 'savefig.bbox': 'tight',
    'legend.frameon': False,
})


def read_csv(path: Path):
    if not path.exists():
        return []
    with open(path, newline='') as stream:
        return list(csv.DictReader(stream))


def load_trials(runs: Path):
    trials = []
    for result in sorted(runs.glob('*/result.json')):
        data = json.loads(result.read_text())
        data['directory'] = result.parent
        trials.append(data)
    return trials


def series(directory: Path):
    """Time-series columns of one trial as arrays, plus its events."""
    rows = read_csv(directory / 'timeseries.csv')
    if not rows:
        return None, {}
    column = {
        key: np.array([float(row[key]) for row in rows])
        for key in rows[0] if key != 'state'}
    column['state'] = np.array([row['state'] for row in rows])
    keep = np.concatenate([[True], np.diff(column['t']) > 0])
    column = {key: value[keep] for key, value in column.items()}
    events = {}
    for row in read_csv(directory / 'events.csv'):
        events.setdefault(row['event'], float(row['t']))
    return column, events


def values(trials, scenario, filter_model, key, successful_only=False):
    return [
        trial[key] for trial in trials
        if trial['scenario'] == scenario and trial['filter'] == filter_model
        and trial.get(key) is not None
        and (trial['success'] or not successful_only)]


def mean_std(items, scale=100.0):
    if not items:
        return '–'
    text = f'{np.mean(items) * scale:.1f}'
    if len(items) > 1:
        text += f' ± {np.std(items, ddof=1) * scale:.1f}'
    return text.replace('.', ',')


def write_tables(trials, output: Path):
    keys = ['scenario', 'filter', 'trial', 'speed', 'path', 'success', 'failure',
            'follow_rmse_m', 'follow_max_m', 'estimate_pos_rmse_m',
            'estimate_vel_rmse_m_s', 'touchdown_time_s', 'touchdown_offset_m',
            'touchdown_offset_forward_m', 'touchdown_offset_left_m',
            'touchdown_rel_speed_m_s', 'touchdown_sink_m_s', 'final_offset_m',
            'landing_aborts', 'wall_s']
    with open(output / 'trials.csv', 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(trials)

    header = [
        'scenario', 'filter', 'trials', 'successes', 'follow_rmse_median_m',
        'estimate_pos_rmse_mean_m', 'estimate_vel_rmse_mean_m_s',
        'touchdown_offset_mean_m', 'touchdown_offset_max_m',
        'touchdown_rel_speed_mean_m_s', 'touchdown_time_mean_s']
    rows, lines = [], [
        '# Kết quả hạ cánh trên UGV di động (chỉ mô phỏng SITL)', '',
        'Sai số tính theo ground truth của Gazebo. "Thành công" = drone nằm '
        'trên sàn xe và đã disarm. Số liệu chạm sàn chỉ tính các lần thành '
        'công (trung bình ± độ lệch chuẩn mẫu). Trong hình 2 và 3, vạch ngang là '
        'trung vị, nên có thể khác số trung bình trong bảng.', '',
        '| Kịch bản | Bộ lọc | Thành công | RMSE bám (cm, trung vị) | '
        'Lệch khi chạm (cm) | Vận tốc tương đối (cm/s) | Thời gian hạ (s) |',
        '|---|---|---|---|---|---|---|']
    for scenario in SCENARIOS:
        for filter_model in FILTERS:
            group = [t for t in trials if t['scenario'] == scenario
                     and t['filter'] == filter_model]
            if not group:
                continue
            ok = sum(t['success'] for t in group)

            def pick(key, only=False):
                return values(trials, scenario, filter_model, key, only)

            follow = pick('follow_rmse_m')
            offset = pick('touchdown_offset_m', True)
            speed = pick('touchdown_rel_speed_m_s', True)
            duration = pick('touchdown_time_s', True)
            position = pick('estimate_pos_rmse_m')
            velocity = pick('estimate_vel_rmse_m_s')
            rows.append([
                scenario, filter_model, len(group), ok,
                np.median(follow) if follow else '',
                np.mean(position) if position else '',
                np.mean(velocity) if velocity else '',
                np.mean(offset) if offset else '',
                np.max(offset) if offset else '',
                np.mean(speed) if speed else '',
                np.mean(duration) if duration else ''])
            median = (f'{np.median(follow) * 100:.1f}'.replace('.', ',')
                      if follow else '–')
            lines.append(
                f'| {SCENARIO_LABELS[scenario].replace(chr(10), " ")} '
                f'| {FILTER_LABELS[filter_model]} | {ok}/{len(group)} '
                f'| {median} | {mean_std(offset)} | {mean_std(speed)} '
                f'| {mean_std(duration, 1.0)} |')
    with open(output / 'summary.csv', 'w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)

    failures = {}
    for trial in trials:
        if not trial['success']:
            key = (trial['filter'], trial['failure'])
            failures[key] = failures.get(key, 0) + 1
    if failures:
        lines += ['', '## Nguyên nhân thất bại', '',
                  '| Bộ lọc | Thông báo của script | Số lần |', '|---|---|---|']
        lines += [f'| {FILTER_LABELS[f]} | {reason} | {count} |'
                  for (f, reason), count in sorted(failures.items())]
    return lines


def legend_top(figure, axis):
    handles, labels = axis.get_legend_handles_labels()
    figure.legend(handles, labels, loc='upper center', ncol=len(labels),
                  bbox_to_anchor=(0.5, 1.04))


def figure_success(trials, output: Path):
    scenarios = [s for s in SCENARIOS if any(t['scenario'] == s for t in trials)]
    figure, axis = plt.subplots(figsize=(9, 3.6))
    width = 0.27
    for index, filter_model in enumerate(FILTERS):
        for position, scenario in enumerate(scenarios):
            group = [t for t in trials if t['scenario'] == scenario
                     and t['filter'] == filter_model]
            if not group:
                continue
            ok = sum(t['success'] for t in group)
            x = position + (index - 1) * width
            axis.bar(x, 100 * ok / len(group), width - 0.03,
                     color=COLORS[filter_model],
                     label=FILTER_LABELS[filter_model] if position == 0 else None)
            axis.text(x, 100 * ok / len(group) + 2, f'{ok}/{len(group)}',
                      ha='center', va='bottom', fontsize=8, color=MUTED)
    axis.set_xticks(range(len(scenarios)),
                    [SCENARIO_LABELS[s] for s in scenarios])
    axis.set_ylim(0, 112)
    axis.set_ylabel('Hạ cánh thành công (%)')
    axis.grid(axis='x', visible=False)
    legend_top(figure, axis)
    figure.savefig(output / 'fig1_ti_le_thanh_cong.png')
    plt.close(figure)


def dot_panel(axis, trials, scenarios, key, scale, successful_only):
    for index, filter_model in enumerate(FILTERS):
        first = True
        for position, scenario in enumerate(scenarios):
            items = values(trials, scenario, filter_model, key, successful_only)
            if not items:
                continue
            x = position + (index - 1) * 0.24
            items = np.array(items) * scale
            axis.plot(np.full(len(items), x), items, 'o', markersize=5,
                      color=COLORS[filter_model], alpha=0.75,
                      markeredgecolor='white', markeredgewidth=0.6,
                      label=FILTER_LABELS[filter_model] if first else None)
            axis.plot([x - 0.09, x + 0.09], [np.median(items)] * 2,
                      color=COLORS[filter_model], linewidth=2)
            first = False
    axis.set_xticks(range(len(scenarios)),
                    [SCENARIO_LABELS[s] for s in scenarios])
    axis.grid(axis='x', visible=False)


def figure_follow(trials, output: Path):
    scenarios = [s for s in SCENARIOS if any(t['scenario'] == s for t in trials)]
    figure, axis = plt.subplots(figsize=(9, 3.6))
    dot_panel(axis, trials, scenarios, 'follow_rmse_m', 100.0, False)
    axis.set_yscale('log')
    axis.set_ylabel('RMSE bám theo (cm, thang log)')
    legend_top(figure, axis)
    figure.savefig(output / 'fig2_sai_so_bam.png')
    plt.close(figure)


def figure_offset(trials, output: Path):
    scenarios = [s for s in SCENARIOS if any(t['scenario'] == s for t in trials)]
    figure, axis = plt.subplots(figsize=(9, 3.4))
    dot_panel(axis, trials, scenarios, 'touchdown_offset_m', 100.0, True)
    axis.set_ylim(bottom=0)
    axis.set_ylabel('Lệch tâm khi chạm sàn (cm)')
    legend_top(figure, axis)
    figure.savefig(output / 'fig3_lech_khi_cham.png')
    plt.close(figure)


def figure_deck(trials, output: Path):
    figure, axes = plt.subplots(1, 3, figsize=(9.6, 3.6), sharex=True,
                                sharey=True)
    for axis, filter_model in zip(axes, FILTERS):
        # Deck 1.2 x 1.0 m, big marker left of the centre, package at centre.
        axis.add_patch(Rectangle((-0.5, -0.6), 1.0, 1.2, facecolor='#f2f2f2',
                                 edgecolor='#999999'))
        axis.add_patch(Rectangle((-0.215 - 0.125, -0.125), 0.25, 0.25,
                                 facecolor='none', edgecolor=MUTED))
        axis.add_patch(Rectangle((-0.04, -0.04), 0.08, 0.08, facecolor='none',
                                 edgecolor=MUTED))
        items = [t for t in trials if t['filter'] == filter_model
                 and t['success'] and t.get('touchdown_offset_m') is not None]
        total = sum(t['filter'] == filter_model for t in trials)
        axis.plot([-t['touchdown_offset_left_m'] for t in items],
                  [t['touchdown_offset_forward_m'] for t in items], 'o',
                  color=COLORS[filter_model], markersize=5,
                  markeredgecolor='white', markeredgewidth=0.6)
        axis.set_title(f'{FILTER_LABELS[filter_model]}\n'
                       f'{len(items)}/{total} lần thành công', fontsize=10)
        axis.set_aspect('equal')
        axis.set_xlim(-0.55, 0.55)
        axis.set_ylim(-0.65, 0.65)
        axis.set_xlabel('← trái   phải → (m)')
        axis.grid(False)
    axes[0].set_ylabel('Phía trước xe (m)')
    figure.savefig(output / 'fig4_diem_cham_tren_san.png')
    plt.close(figure)


def replay_errors(trials):
    """Prediction error after withholding detections, straight vs turning."""
    errors = {(kind, f, d): [] for kind in ('straight', 'turning')
              for f in FILTERS for d in DROPOUTS_S}
    used = 0
    for trial in trials:
        # One common input for all three filters: the logs of the CTRV runs.
        if trial['filter'] != 'ctrv' or trial['scenario'] == 'static':
            continue
        column, events = series(trial['directory'])
        measurements = [
            (float(r['t']), float(r['n']), float(r['e']), float(r['std']))
            for r in read_csv(trial['directory'] / 'measurements.csv')]
        if column is None or 'ugv_start' not in events or not measurements:
            continue
        used += 1
        t = column['t']
        truth_n = column['n'] + column['ugv_y'] - column['uav_y']
        truth_e = column['e'] + column['ugv_x'] - column['uav_x']
        yaw = np.unwrap(column['ugv_yaw'])
        end = events.get('follow_touchdown', t[-1])
        stamps = np.array([m[0] for m in measurements])
        for filter_model in FILTERS:
            tracker = TargetTracker(filter_model, accel_std=2.0,
                                    yaw_accel_std=2.0)
            fed = 0
            for start in np.arange(events['ugv_start'] + 3.0, end, 0.5):
                while fed < len(measurements) and measurements[fed][0] <= start:
                    time_s, north, east, std = measurements[fed]
                    tracker.update(time_s, [north, east], std)
                    fed += 1
                if fed == 0 or start - stamps[fed - 1] > 0.3:
                    continue
                for dropout in DROPOUTS_S:
                    later = start + dropout
                    if later > end:
                        continue
                    estimate = tracker.estimate(later)
                    error = math.hypot(
                        estimate.position[0] - np.interp(later, t, truth_n),
                        estimate.position[1] - np.interp(later, t, truth_e))
                    turned = abs(np.interp(later, t, yaw)
                                 - np.interp(start, t, yaw))
                    kind = 'turning' if turned > math.radians(8) else 'straight'
                    errors[(kind, filter_model, dropout)].append(error)
    return errors, used


def figure_dropout(errors, output: Path):
    figure, axes = plt.subplots(1, 2, figsize=(9.6, 3.6), sharey=True)
    for axis, (kind, title) in zip(
            axes, [('straight', 'Xe đang đi thẳng'),
                   ('turning', 'Xe đang rẽ (đổi hướng > 8°)')]):
        for filter_model in FILTERS:
            points = [(d, np.median(errors[(kind, filter_model, d)]))
                      for d in DROPOUTS_S if errors[(kind, filter_model, d)]]
            if not points:
                continue
            x, y = zip(*points)
            axis.plot(x, y, '-o', color=COLORS[filter_model], linewidth=2,
                      markersize=6, label=FILTER_LABELS[filter_model])
            axis.annotate(f'{y[-1]:.2f}'.replace('.', ','), (x[-1], y[-1]),
                          textcoords='offset points', xytext=(6, -3),
                          fontsize=8, color=MUTED)
        axis.set_title(title, fontsize=10)
        axis.set_xlabel('Thời gian mất marker (s)')
        axis.set_xlim(0.1, 2.25)
        axis.set_ylim(bottom=0)
    axes[0].set_ylabel('Sai số vị trí dự đoán (m, trung vị)')
    legend_top(figure, axes[0])
    figure.savefig(output / 'fig5_du_doan_khi_mat_marker.png')
    plt.close(figure)


def dropout_table(errors):
    lines = ['', '## Dự đoán khi mất marker (phát lại offline)', '',
             'Sai số vị trí trung vị (m) so với ground truth sau khi ngừng cấp '
             'phép đo cho bộ lọc.', '',
             '| Trạng thái xe | Bộ lọc | '
             + ' | '.join(f'{d:g} s'.replace('.', ',') for d in DROPOUTS_S)
             + ' | Số mẫu (ở 1 s) |',
             '|---|---|' + '---|' * (len(DROPOUTS_S) + 1)]
    for kind, title in (('straight', 'Đi thẳng'), ('turning', 'Đang rẽ')):
        for filter_model in FILTERS:
            cells = [
                f'{np.median(errors[(kind, filter_model, d)]):.3f}'
                .replace('.', ',') if errors[(kind, filter_model, d)] else '–'
                for d in DROPOUTS_S]
            lines.append(
                f'| {title} | {FILTER_LABELS[filter_model]} | '
                + ' | '.join(cells)
                + f' | {len(errors[(kind, filter_model, 1.0)])} |')
    return lines


def representative(trials, scenario, filter_model):
    """The successful trial with the median touchdown offset."""
    items = sorted(
        (t for t in trials if t['scenario'] == scenario
         and t['filter'] == filter_model and t['success']
         and t.get('touchdown_offset_m') is not None),
        key=lambda t: t['touchdown_offset_m'])
    return items[len(items) // 2] if items else None


def figure_trajectory(trials, output: Path):
    figure, axes = plt.subplots(2, 3, figsize=(9.6, 6.6))
    for row, scenario in zip(axes, ('turn10', 'turn15')):
        for axis, filter_model in zip(row, FILTERS):
            group = [t for t in trials if t['scenario'] == scenario
                     and t['filter'] == filter_model]
            axis.set_aspect('equal', adjustable='datalim')
            axis.set_title(
                f'{SCENARIO_LABELS[scenario].replace(chr(10), " ")} · '
                f'{FILTER_LABELS[filter_model]}', fontsize=9)
            if not group:
                continue
            trial = min(group, key=lambda t: t['trial'])
            column, events = series(trial['directory'])
            if column is None or 'ugv_start' not in events:
                continue
            keep = column['t'] >= events['ugv_start']
            if trial['success']:
                keep &= column['t'] <= events.get('follow_touchdown', 1e9)
            axis.plot(column['ugv_x'][keep], column['ugv_y'][keep],
                      color='#999999', linewidth=4, label='UGV')
            axis.plot(column['uav_x'][keep], column['uav_y'][keep],
                      color=COLORS[filter_model], linewidth=2, label='Drone')
            end = np.flatnonzero(keep)[-1]
            axis.plot(column['uav_x'][end], column['uav_y'][end],
                      'o' if trial['success'] else 'X', markersize=9,
                      color=INK, markeredgecolor='white')
            axis.set_xlabel('Đông (m)')
        row[0].set_ylabel('Bắc (m)')
    figure.text(0.5, -0.01,
                'Đường xám: UGV. Đường màu: drone. ● chạm sàn xe, ✕ thất bại.',
                ha='center', fontsize=9, color=MUTED)
    figure.tight_layout()
    figure.savefig(output / 'fig6_quy_dao.png')
    plt.close(figure)


def figure_landing(trials, output: Path):
    trial = (representative(trials, 'turn10', 'ctrv')
             or next((t for t in trials if t['success']), None))
    if trial is None:
        return
    column, events = series(trial['directory'])
    start = events['ugv_start']
    end = events.get('landed', column['t'][-1]) + 1.0
    keep = (column['t'] >= start) & (column['t'] <= end)
    t = column['t'][keep] - start
    error = np.hypot(column['ugv_x'] - column['uav_x'],
                     column['ugv_y'] - column['uav_y'])[keep]
    rest = trial.get('rest_height_m', 0.29)
    height = column['uav_z'][keep] - rest
    speed = np.hypot(column['vn'], column['ve'])[keep]
    figure, axes = plt.subplots(3, 1, figsize=(9, 6), sharex=True)
    for axis, data, label in zip(
            axes, (error * 100, height, speed),
            ('Lệch ngang (cm)', 'Cao hơn sàn (m)', 'Tốc độ drone (m/s)')):
        axis.plot(t, data, color=COLORS[trial['filter']], linewidth=2)
        axis.set_ylabel(label)
        for name, text in (('landing_requested', 'lệnh hạ'),
                           ('follow_commit', 'commit'),
                           ('follow_touchdown', 'chạm sàn')):
            if name in events:
                axis.axvline(events[name] - start, color='#999999',
                             linestyle='--', linewidth=1)
                if axis is axes[0]:
                    axis.text(events[name] - start, 1.02, text,
                              transform=axis.get_xaxis_transform(),
                              ha='center', fontsize=8, color=MUTED)
    axes[-1].set_xlabel('Thời gian từ lúc UGV bắt đầu chạy (s)')
    axes[0].set_title(
        f'{SCENARIO_LABELS[trial["scenario"]].replace(chr(10), " ")} · '
        f'{FILTER_LABELS[trial["filter"]]} · lần {trial["trial"]}',
        fontsize=10, pad=16)
    figure.savefig(output / 'fig7_mot_lan_ha_canh.png')
    plt.close(figure)


def copy_images(trials, output: Path):
    images = output / 'images'
    images.mkdir(exist_ok=True)
    for scenario in SCENARIOS:
        # Snapshots exist only for the trials recorded with video.
        items = [t for t in trials if t['scenario'] == scenario
                 and t['filter'] == 'ctrv' and t['success']
                 and (t['directory'] / 'deck_landed.png').exists()]
        if not items:
            continue
        for name in ('deck_commit', 'deck_landed', 'down_follow'):
            source = items[0]['directory'] / f'{name}.png'
            if source.exists():
                shutil.copy(source, images / f'{scenario}_{name}.png')


def make_clips(trials, clips: Path):
    """Chase view and onboard view side by side, flight portion only."""
    clips.mkdir(parents=True, exist_ok=True)
    for trial in trials:
        directory = trial['directory']
        chase, onboard = directory / 'chase.mp4', directory / 'onboard.mp4'
        if not chase.exists() or not onboard.exists():
            continue
        _, events = series(directory)
        start = max(0.0, events.get('ugv_start', 3.0) - 3.0)
        suffix = 'thanhcong' if trial['success'] else 'thatbai'
        target = clips / f'{directory.name}_{suffix}.mp4'
        subprocess.run(
            ['ffmpeg', '-v', 'error', '-y',
             '-ss', f'{start:.2f}', '-i', str(chase),
             '-ss', f'{start:.2f}', '-i', str(onboard),
             '-filter_complex',
             '[0:v]scale=640:480[a];[1:v]scale=640:480[b];[a][b]hstack',
             '-c:v', 'libx264', '-crf', '26', '-pix_fmt', 'yuv420p',
             '-shortest', str(target)], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument(
        '--runs', default=WORKSPACE / 'artifacts/moving_platform/runs',
        type=Path)
    parser.add_argument(
        '--output', default=WORKSPACE / 'docs/results/006_moving_platform',
        type=Path)
    parser.add_argument('--clips', action='store_true',
                        help='also join chase and onboard videos')
    args = parser.parse_args()
    trials = load_trials(args.runs)
    if not trials:
        raise SystemExit(f'no result.json under {args.runs}')
    args.output.mkdir(parents=True, exist_ok=True)

    lines = write_tables(trials, args.output)
    errors, used = replay_errors(trials)
    if used:
        figure_dropout(errors, args.output)
        lines += dropout_table(errors)
    (args.output / 'summary.md').write_text('\n'.join(lines) + '\n')
    figure_success(trials, args.output)
    figure_follow(trials, args.output)
    figure_offset(trials, args.output)
    figure_deck(trials, args.output)
    figure_trajectory(trials, args.output)
    figure_landing(trials, args.output)
    copy_images(trials, args.output)
    if args.clips:
        make_clips(trials, args.runs.parent / 'clips')
    print(f'{len(trials)} trials, '
          f'{sum(t["success"] for t in trials)} successful -> {args.output}')


if __name__ == '__main__':
    main()
