"""Plot both visual PID attempts and subsequent QGC Land in the 09:45 run."""

from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from plot_two_marker_landing import read_bag, read_truth, event_time, write_interactive


BAG = Path('artifacts/gazebo_aruco_landing/landing_20261206_094549')
ULOG = Path('/home/dolphiinn/Documents/px4-myself/firmware/PX4-Autopilot/'
            'build/px4_sitl_default/rootfs/log/2026-12-06/02_45_11.ulg')
PREFIX = Path('artifacts/gazebo_aruco_landing/flight_20261206_094549')
PLOTLY_SOURCE = Path('artifacts/gazebo_aruco_landing/'
                     'pid_trajectory_20261205_160343_interactive.html')


def main():
    poses, states, active, modes = read_bag(BAG)
    truth, truth_time, selected, start_log, end_log, to_log, start_bag, land_bag = (
        read_truth(ULOG, modes, states))
    searches = [t for t, state in states if state == 'search' and t >= start_bag]
    aborts = [t for t, state in states if state == 'abort' and t >= start_bag]
    attempts = []
    for search in searches:
        end = next((t for t in aborts if t > search), land_bag)
        switch = event_time(active, 1, search)
        if switch < end:
            attempts.append((search, switch, end))
    if len(attempts) != 2:
        raise RuntimeError(f'Expected two aborted visual attempts, got {attempts}')

    elapsed = truth_time[selected] - start_log
    north, east, altitude = (truth[key][selected] for key in ('x', 'y', 'z'))
    altitude = -altitude
    events = [('PID start 1', 0, 'green', 'circle')]
    for number, (start, switch, end) in enumerate(attempts, 1):
        for label, bag_time, color, symbol in [
                (f'ID 1 switch {number}', switch, 'orange', 'diamond'),
                (f'Abort {number}', end, 'purple', 'square')]:
            index = int(np.argmin(abs(elapsed - (to_log(bag_time) - start_log))))
            events.append((label, index, color, symbol))
    land_index = int(np.argmin(abs(elapsed - (to_log(land_bag) - start_log))))
    events.extend([('QGC Land', land_index, 'blue', 'circle'),
                   ('Ground contact', len(elapsed)-1, 'red', 'x')])

    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection='3d')
    ax.plot(north, east, altitude, color='#537ba1', linewidth=1, alpha=0.7)
    colors = ax.scatter(north[::8], east[::8], altitude[::8],
                        c=elapsed[::8], cmap='viridis', s=7)
    for label, index, color, symbol in events:
        ax.scatter([north[index]], [east[index]], [altitude[index]],
                   color=color, s=85, marker='X' if symbol == 'x' else 'o',
                   label=label, depthshade=False)
    ax.set(xlabel='North (m)', ylabel='East (m)',
           zlabel='Gazebo ground-truth altitude (m)',
           title='09:45 SITL | two PID attempts, then QGC Land')
    ax.view_init(elev=24, azim=-58)
    ax.legend(loc='upper left', fontsize=8)
    fig.colorbar(colors, ax=ax, shrink=0.65,
                 label='Seconds since first PID SEARCH')
    fig.savefig(str(PREFIX) + '_trajectory_3d.png', dpi=180,
                bbox_inches='tight')
    plt.close(fig)
    if PLOTLY_SOURCE.is_file():
        write_interactive(Path(str(PREFIX) + '_trajectory_3d.html'),
                          north, east, altitude, elapsed, events, PLOTLY_SOURCE)

    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    for number, (start, switch, end) in enumerate(attempts, 1):
        for marker_id, left, right, color in [
                (0, start, switch, '#1f77b4'),
                (1, switch, end, '#e67700')]:
            pose = poses[marker_id]
            segment = pose[(pose[:, 0] >= left) & (pose[:, 0] < right)]
            if not len(segment):
                continue
            t = segment[:, 0] - start_bag
            values = (segment[:, 1], segment[:, 2],
                      np.degrees(segment[:, 3]),
                      np.hypot(segment[:, 1], segment[:, 2]))
            for ax, value in zip(axes, values):
                ax.plot(t, value, color=color, linewidth=1.0,
                        marker='.', markersize=2,
                        label=f'Attempt {number} ID {marker_id}')
            print(f'attempt={number} ID={marker_id} samples={len(segment)} '
                  f'last_horizontal_m={values[3][-1]:.3f} '
                  f'last_yaw_deg={values[2][-1]:.2f}')
        for ax in axes:
            ax.axvline(switch-start_bag, color='orange', linestyle='--',
                       alpha=0.55)
            ax.axvline(end-start_bag, color='purple', linestyle=':',
                       alpha=0.75)
    for ax, label in zip(axes, ['Forward offset (m)', 'Left offset (m)',
                                'Yaw error (deg)', 'Horizontal norm (m)']):
        ax.axhline(0, color='grey', linewidth=0.6)
        ax.grid(alpha=0.25)
        ax.set_ylabel(label)
    axes[0].legend(loc='upper right', fontsize=8)
    axes[-1].set_xlabel('Seconds since first PID SEARCH')
    fig.suptitle('09:45 marker tracking | two visual attempts')
    fig.tight_layout()
    fig.savefig(str(PREFIX) + '_marker_tracking_error.png', dpi=180)
    plt.close(fig)
    print(f'first_search_bag_s={start_bag:.2f} contact_ulog_s={end_log:.2f} '
          f'trajectory_duration_s={elapsed[-1]:.2f}')
    for suffix in ('_trajectory_3d.png', '_trajectory_3d.html',
                   '_marker_tracking_error.png'):
        path = Path(str(PREFIX) + suffix)
        if path.is_file():
            print(path)


if __name__ == '__main__':
    main()
