"""Overview figures for several two-marker SITL landings (3 + 2 grid).

Writes two compact figures with one cell per run:
  <prefix>_tracking_overview.png        forward/left/yaw/horizontal error
  <prefix>_range_altitude_overview.png  camera-marker range and PX4 altitude

Run after sourcing ROS Humble and the workspace. Each --run is BAG:ULOG:LABEL.
Reuses the readers of plot_two_marker_landing.py so the numbers match the
single-run plots.
"""

import argparse
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec
from matplotlib.lines import Line2D
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plot_two_marker_landing as single  # noqa: E402

BLUE, ORANGE, GREY = '#1f77b4', '#e67700', '#777777'


def load_run(bag, ulog):
    poses, states, active, modes = single.read_bag(bag)
    (truth, truth_time, sel, start_log, end_log, to_log,
     start_bag, land_bag) = single.read_truth(ulog, modes, states)
    switch_bag = single.event_time(active, 1, start_bag)
    latch_bag = None
    for name in ('visual_final_descent', 'blind_final_descent',
                 'px4_land', 'abort'):
        try:
            latch_bag = single.event_time(states, name, start_bag)
            break
        except RuntimeError:
            continue
    if latch_bag is None:
        raise RuntimeError('no latch/land/abort event')
    scale = (to_log(land_bag) - start_log) / (land_bag - start_bag)
    contact_bag = start_bag + (end_log - start_log) / scale
    path = (truth_time[sel] - start_log, truth['x'][sel], truth['y'][sel],
            -truth['z'][sel])
    return dict(poses=poses, start=start_bag, switch=switch_bag, path=path,
                latch=latch_bag, contact=contact_bag, to_log=to_log,
                start_log=start_log, end_log=end_log, ulog=ulog)


def tracking_series(run):
    """Return {key: [(t, values...)]} for active ID0, active ID1, observed."""
    p, s = run['poses'], run['start']
    out = []
    for mid, lo, hi, color, ls in (
            (0, s, run['switch'], BLUE, '-'),
            (1, run['switch'], run['latch'], ORANGE, '-')):
        a = p[mid]
        a = a[(a[:, 0] >= lo) & (a[:, 0] < hi)]
        out.append((a, color, ls))
    a = p[1]
    a = a[(a[:, 0] >= run['latch']) & (a[:, 0] <= run['contact'])]
    out.append((a, GREY, ':'))
    return out


def cell_grid(figure, rows, hspace=0.12):
    outer = GridSpec(2, 6, figure=figure, wspace=0.5, hspace=hspace)
    spots = [outer[0, 0:2], outer[0, 2:4], outer[0, 4:6],
             outer[1, 0:2], outer[1, 2:4]]
    return outer, spots


def tracking_figure(runs, path):
    figure = plt.figure(figsize=(6.6, 8.2))
    _, spots = cell_grid(figure, 4)
    labels = ['Fwd err (m)', 'Left err (m)', 'Yaw err (deg)', 'Horiz. (m)']
    data = [tracking_series(r) for r in runs]

    def values(a):
        return (a[:, 1], a[:, 2], np.degrees(a[:, 3]),
                np.hypot(a[:, 1], a[:, 2]))
    limits = []
    for k in range(4):
        lo = min(values(a)[k].min() for d in data for a, _, _ in d if len(a))
        hi = max(values(a)[k].max() for d in data for a, _, _ in d if len(a))
        pad = 0.05 * (hi - lo)
        limits.append((lo - pad, hi + pad))
    tmax = max(r['contact'] - r['start'] for r in runs)
    for n, (spot, run, series) in enumerate(zip(spots, runs, data)):
        inner = GridSpecFromSubplotSpec(4, 1, subplot_spec=spot, hspace=0.12,
                                        wspace=0.0)
        first = None
        for k in range(4):
            ax = figure.add_subplot(inner[k], sharex=first)
            first = first or ax
            for a, color, ls in series:
                if len(a):
                    ax.plot(a[:, 0] - run['start'], values(a)[k], color=color,
                            linestyle=ls, linewidth=0.9)
            ax.axhline(0, color='grey', linewidth=0.4)
            ax.axvline(run['switch'] - run['start'], color='orange',
                       linestyle='--', linewidth=0.6, alpha=0.8)
            ax.axvline(run['latch'] - run['start'], color='purple',
                       linestyle='--', linewidth=0.6, alpha=0.8)
            ax.axvline(run['contact'] - run['start'], color='red',
                       linestyle=':', linewidth=0.7, alpha=0.8)
            ax.set_ylim(*limits[k])
            ax.set_xlim(0, tmax * 1.02)
            ax.grid(alpha=0.25, linewidth=0.3)
            ax.tick_params(labelsize=5, length=2, pad=1)
            if n in (0, 3):
                ax.set_ylabel(labels[k], fontsize=5.5, labelpad=1)
            else:
                ax.tick_params(labelleft=False)
            if k < 3:
                ax.tick_params(labelbottom=False)
            if k == 0:
                ax.set_title(run['label'], fontsize=7, pad=2)
            if k == 3:
                ax.set_xlabel('Seconds since PID SEARCH', fontsize=5.5,
                              labelpad=1)
    legend(figure, figure.add_subplot(GridSpec(2, 6)[1, 4:6]), True)
    figure.subplots_adjust(left=0.07, right=0.99, top=0.96, bottom=0.05)
    figure.savefig(path, dpi=220)
    plt.close(figure)


def legend(figure, ax, tracking):
    ax.axis('off')
    handles = [Line2D([], [], color=BLUE, label='ID 0 (active)'),
               Line2D([], [], color=ORANGE, label='ID 1 (active)'),
               Line2D([], [], color=GREY, linestyle=':',
                      label='ID 1 observed after latch'),
               Line2D([], [], color='orange', linestyle='--',
                      label='Switch ID 0 → ID 1'),
               Line2D([], [], color='purple', linestyle='--',
                      label='XY/yaw latch'),
               Line2D([], [], color='red', linestyle=':',
                      label='First contact')]
    if not tracking:
        handles = [Line2D([], [], color=BLUE, label='Camera to ID 0'),
                   Line2D([], [], color=ORANGE, label='Camera to ID 1'),
                   Line2D([], [], color='purple', linestyle=':',
                          label='ID 1 latch gate (0.40 m)'),
                   Line2D([], [], color='#2ca02c', label='PX4 altitude'),
                   Line2D([], [], color='#d62728', linestyle='--',
                          label='PX4 Z target'),
                   Line2D([], [], color='orange', linestyle='--',
                          label='Switch ID 0 → ID 1'),
                   Line2D([], [], color='purple', linestyle='--',
                          label='XY/yaw latch')]
    ax.legend(handles=handles, loc='center', fontsize=6, frameon=False)


def range_figure(runs, path, latch_gate):
    from pyulog import ULog
    figure = plt.figure(figsize=(6.6, 5.2))
    _, spots = cell_grid(figure, 2, hspace=0.3)
    tmax = max(r['end_log'] - r['start_log'] for r in runs)
    series = []
    for run in runs:
        log = ULog(str(run['ulog']), ['vehicle_local_position',
                                      'trajectory_setpoint'])
        origin = log.start_timestamp
        curves = {}
        for name, key in (('vehicle_local_position', 'z'),
                          ('trajectory_setpoint', 'position[2]')):
            d = log.get_dataset(name).data
            t = (d['timestamp'].astype(float) - origin) / 1e6 - run['start_log']
            alt = -d[key].astype(float)
            m = (t >= 0) & (t <= run['end_log'] - run['start_log']) \
                & np.isfinite(alt)
            curves[name] = (t[m], alt[m])
        series.append(curves)
    rmax = max(r['poses'][i][:, 4].max() for r in runs for i in (0, 1)
               if len(r['poses'][i])) * 1.03
    amax = max(c['vehicle_local_position'][1].max() for c in series) * 1.05
    for n, (spot, run, curves) in enumerate(zip(spots, runs, series)):
        inner = GridSpecFromSubplotSpec(2, 1, subplot_spec=spot, hspace=0.12)
        top = figure.add_subplot(inner[0])
        bottom = figure.add_subplot(inner[1], sharex=top)
        to_el = lambda t: run['to_log'](t) - run['start_log']
        for mid, color, lo, hi in ((0, BLUE, run['start'], run['switch']),
                                   (1, ORANGE, run['switch'], run['latch'])):
            a = run['poses'][mid]
            a = a[(a[:, 0] >= lo) & (a[:, 0] <= hi)]
            if len(a):
                top.plot(to_el(a[:, 0]), a[:, 4], color=color, linewidth=0.9)
        top.axhline(latch_gate, color='purple', linestyle=':', linewidth=0.7)
        t, alt = curves['vehicle_local_position']
        bottom.plot(t, alt, color='#2ca02c', linewidth=0.9)
        t, alt = curves['trajectory_setpoint']
        bottom.plot(t, alt, color='#d62728', linestyle='--', linewidth=0.8)
        for ax in (top, bottom):
            ax.axvline(to_el(run['switch']), color='orange', linestyle='--',
                       linewidth=0.6, alpha=0.8)
            ax.axvline(to_el(run['latch']), color='purple', linestyle='--',
                       linewidth=0.6, alpha=0.8)
            ax.set_xlim(0, tmax * 1.02)
            ax.grid(alpha=0.25, linewidth=0.3)
            ax.tick_params(labelsize=5, length=2, pad=1)
        top.set_ylim(0, rmax)
        bottom.set_ylim(-0.05, amax)
        top.tick_params(labelbottom=False)
        top.set_title(run['label'], fontsize=7, pad=2)
        bottom.set_xlabel('Seconds since PID SEARCH (ULog clock)',
                          fontsize=5.5, labelpad=1)
        if n in (0, 3):
            top.set_ylabel('Camera–marker\nrange (m)', fontsize=5.5, labelpad=1)
            bottom.set_ylabel('PX4 altitude (m)', fontsize=5.5, labelpad=1)
        else:
            top.tick_params(labelleft=False)
            bottom.tick_params(labelleft=False)
    legend(figure, figure.add_subplot(GridSpec(2, 6)[1, 4:6]), False)
    figure.subplots_adjust(left=0.07, right=0.99, top=0.95, bottom=0.07)
    figure.savefig(path, dpi=220)
    plt.close(figure)


def trajectory_figure(runs, path):
    """3D ground-truth paths with Phase 1/2/3 planes (ID 0, ID 1, latched)."""
    figure = plt.figure(figsize=(8, 9))
    axis = figure.add_subplot(111, projection='3d')
    colors = ['#1f77b4', '#d62728', '#2ca02c', '#9467bd', '#8c564b']
    switch_alt, latch_alt, contacts = [], [], []
    for run in runs:
        t, x, y, alt = run['path']
        at = lambda bag: float(np.interp(run['to_log'](bag) - run['start_log'],
                                         t, alt))
        switch_alt.append(at(run['switch']))
        latch_alt.append(at(run['latch']))
        contacts.append((x[-1], y[-1]))
    ref = np.mean(np.array(contacts), axis=0)
    levels = (float(np.mean(switch_alt)), float(np.mean(latch_alt)))
    xs = np.concatenate([r['path'][1] for r in runs] + [[ref[0]]])
    ys = np.concatenate([r['path'][2] for r in runs] + [[ref[1]]])
    x0, x1, y0, y1 = xs.min() - 0.1, xs.max() + 0.1, ys.min() - 0.1, ys.max() + 0.1
    top = max(r['path'][3].max() for r in runs) + 0.2
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
    for height, color in ((top, '#7b2fdb'), (levels[0], '#17c3b2'),
                          (levels[1], '#ff4fd8')):
        axis.plot([c[0] for c in corners], [c[1] for c in corners],
                  [height] * 5, linestyle='--', color=color, linewidth=1.2)
    for index, run in enumerate(runs):
        t, x, y, alt = run['path']
        color = colors[index % len(colors)]
        axis.plot(x, y, alt, linestyle='-.', linewidth=2.0, color=color,
                  label=run['label'])
        axis.scatter(x[0], y[0], alt[0], s=60, color=color,
                     edgecolors='black', zorder=5)
        axis.text(x[0], y[0], alt[0] + 0.12, 'Start', color=color, fontsize=8)
    axis.scatter(ref[0], ref[1], 0.0, s=80, color='red', marker='o',
                 zorder=6, label='Reference point (mean first contact)')
    axis.text(ref[0], ref[1], 0.05, ' Reference point', color='red')
    mids = ((top + levels[0]) / 2, (levels[0] + levels[1]) / 2, levels[1] / 2)
    for number, height in enumerate(mids, start=1):
        axis.text(x1 + 0.05, y1, height, f'Phase {number}', fontsize=10)
    axis.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)', zlim=(0, top + 0.3))
    axis.set_box_aspect((x1 - x0, y1 - y0, 2.2))
    axis.view_init(elev=18, azim=-58)
    axis.legend(loc='upper left', fontsize=8)
    figure.suptitle('Two-marker landing | ground-truth trajectories')
    figure.tight_layout()
    figure.savefig(path, dpi=180)
    plt.close(figure)
    print('phase planes (m): top %.2f, switch %.2f, latch %.2f' % (top, *levels))
    print('switch alt', np.round(switch_alt, 2), 'latch alt', np.round(latch_alt, 2))
    print('contact xy', np.round(contacts, 3).tolist(),
          'spread', float(np.max(np.linalg.norm(np.array(contacts) - ref, axis=1))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', action='append', required=True,
                        help='BAG:ULOG:LABEL (five runs for the 3+2 layout)')
    parser.add_argument('--output-prefix', type=Path, required=True)
    parser.add_argument('--latch-range-m', type=float, default=0.40)
    args = parser.parse_args()
    runs = []
    for spec in args.run:
        bag, ulog, label = spec.split(':', 2)
        run = load_run(Path(bag), Path(ulog))
        run['label'] = label
        runs.append(run)
    if len(runs) != 5:
        raise SystemExit('the 3+2 layout needs exactly five --run entries')
    args.output_prefix.parent.mkdir(parents=True, exist_ok=True)
    tracking_figure(runs, str(args.output_prefix) + '_tracking_overview.png')
    range_figure(runs, str(args.output_prefix) + '_range_altitude_overview.png',
                 args.latch_range_m)
    trajectory_figure(runs, str(args.output_prefix) + '_trajectory_3d_overview.png')


if __name__ == '__main__':
    main()
