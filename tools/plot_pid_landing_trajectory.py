"""Plot the estimated PX4 trajectory for the December 5 SITL landing."""

from pathlib import Path
import site
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
# PX4 log parser is installed in the user site; keep system NumPy ahead of it.
sys.path.append(site.getusersitepackages())
from pyulog import ULog


LOG = Path('/home/dolphiinn/Documents/px4-myself/firmware/PX4-Autopilot/'
           'build/px4_sitl_default/rootfs/log/2026-12-05/15_24_41.ulg')
OUTPUT = Path('artifacts/gazebo_aruco_landing/pid_trajectory_20261205.png')
START_UTC = 1796484470.167638725  # Landing SEARCH in the ROS PID log.


def main():
    log = ULog(str(LOG), ['vehicle_local_position',
                          'vehicle_local_position_groundtruth'])
    boot_utc = log.msg_info_dict['boot_time_utc_us']
    truth = log.get_dataset('vehicle_local_position_groundtruth').data
    truth_time = (truth['timestamp'].astype(np.float64) + boot_utc) / 1e6
    touchdown = ((truth_time > START_UTC)
                 & (truth['z'] >= -0.015)
                 & (np.abs(truth['vz']) < 0.03))
    if not np.any(touchdown):
        raise RuntimeError('No near-ground stationary sample after PID start')
    end_utc = truth_time[np.flatnonzero(touchdown)[0]]

    position = log.get_dataset('vehicle_local_position').data
    time_utc = (position['timestamp'].astype(np.float64) + boot_utc) / 1e6
    selected = (time_utc >= START_UTC) & (time_utc <= end_utc)
    if not np.any(selected):
        raise RuntimeError('No PX4 local-position samples in landing window')
    elapsed = time_utc[selected] - START_UTC
    north = position['x'][selected]
    east = position['y'][selected]
    altitude = -position['z'][selected]

    figure = plt.figure(figsize=(11, 7.5))
    axis = figure.add_subplot(111, projection='3d')
    line = axis.scatter(north[::8], east[::8], altitude[::8],
                        c=elapsed[::8], cmap='viridis', s=7, alpha=0.8)
    axis.plot(north, east, altitude, color='steelblue', linewidth=0.9,
              alpha=0.5)
    axis.scatter([north[0]], [east[0]], [altitude[0]], color='green',
                 s=90, label='PID start', depthshade=False)
    axis.scatter([north[-1]], [east[-1]], [altitude[-1]], color='red',
                 marker='X', s=120, label='Near-ground contact',
                 depthshade=False)
    axis.set_xlabel('North (m)')
    axis.set_ylabel('East (m)')
    axis.set_zlabel('PX4 local altitude (m)')
    axis.set_title('PX4 SITL landing trajectory | 2026-12-05')
    axis.view_init(elev=22, azim=-58)
    axis.legend(loc='upper left')
    figure.colorbar(line, ax=axis, shrink=0.65, pad=0.1,
                    label='Time since PID start (s)')
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=180, bbox_inches='tight')
    print(f'output={OUTPUT} duration_s={elapsed[-1]:.2f} '
          f'samples={len(elapsed)} start=({north[0]:.3f}, '
          f'{east[0]:.3f}, {altitude[0]:.3f}) '
          f'end=({north[-1]:.3f}, {east[-1]:.3f}, {altitude[-1]:.3f})')


if __name__ == '__main__':
    main()
