"""Plot PX4 tracking errors during the 2026-12-05 ArUco SITL landing."""

from pathlib import Path
import site
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.append(site.getusersitepackages())
from pyulog import ULog


LOG = Path('/home/dolphiinn/Documents/px4-myself/firmware/PX4-Autopilot/'
           'build/px4_sitl_default/rootfs/log/2026-12-05/15_24_41.ulg')
OUTPUT = Path('artifacts/gazebo_aruco_landing/pid_tracking_error_20261205.png')
START_UTC = 1796484470.167638725
LATCH_UTC = 1796484495.909734855


def main():
    log = ULog(str(LOG), ['trajectory_setpoint', 'vehicle_local_position',
                          'vehicle_local_position_groundtruth'])
    boot_utc = log.msg_info_dict['boot_time_utc_us']
    truth = log.get_dataset('vehicle_local_position_groundtruth').data
    truth_time = (truth['timestamp'].astype(float) + boot_utc) / 1e6
    near_ground = ((truth_time > START_UTC)
                   & (truth['z'] >= -0.015)
                   & (np.abs(truth['vz']) < 0.03))
    if not near_ground.any():
        raise RuntimeError('No near-ground stationary sample after PID start')
    contact_utc = truth_time[np.flatnonzero(near_ground)[0]]

    setpoint = log.get_dataset('trajectory_setpoint').data
    setpoint_time = (setpoint['timestamp'].astype(float) + boot_utc) / 1e6
    window = (setpoint_time >= START_UTC) & (setpoint_time <= contact_utc)
    times = setpoint_time[window]
    if len(times) == 0:
        raise RuntimeError('No setpoint samples in the landing window')

    position = log.get_dataset('vehicle_local_position').data
    position_time = (position['timestamp'].astype(float) + boot_utc) / 1e6
    actual = {key: np.interp(times, position_time, position[key])
              for key in ('x', 'y', 'z', 'vx', 'vy')}
    elapsed = times - START_UTC
    visual = times < LATCH_UTC
    final = times >= LATCH_UTC

    commanded_north = setpoint['velocity[0]'][window]
    commanded_east = setpoint['velocity[1]'][window]
    commanded_z = setpoint['position[2]'][window]
    commanded_x = setpoint['position[0]'][window]
    commanded_y = setpoint['position[1]'][window]

    velocity_north_error = commanded_north - actual['vx']
    velocity_east_error = commanded_east - actual['vy']
    altitude_error = actual['z'] - commanded_z
    position_north_error = commanded_x - actual['x']
    position_east_error = commanded_y - actual['y']
    lateral_error = np.hypot(position_north_error, position_east_error)

    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    axes[0].plot(elapsed[visual], velocity_north_error[visual], label='North')
    axes[0].plot(elapsed[visual], velocity_east_error[visual], label='East')
    axes[0].set_ylabel('Velocity error (m/s)')
    axes[0].legend(loc='upper right')
    axes[1].plot(elapsed[visual], altitude_error[visual], color='tab:orange')
    axes[1].set_ylabel('Altitude error (m)')
    axes[2].plot(elapsed[final], position_north_error[final], label='North')
    axes[2].plot(elapsed[final], position_east_error[final], label='East')
    axes[2].plot(elapsed[final], lateral_error[final], color='black',
                 label='Horizontal magnitude')
    axes[2].set_ylabel('Final XY error (m)')
    axes[2].set_xlabel('Time since PID start (s)')
    axes[2].legend(loc='upper right')
    for axis in axes:
        axis.axhline(0, color='gray', linewidth=0.6)
        axis.axvline(LATCH_UTC - START_UTC, color='tab:red', linestyle='--',
                     linewidth=0.9)
        axis.grid(True, alpha=0.3)
    fig.suptitle('PX4 setpoint tracking | ArUco SITL 2026-12-05')
    fig.tight_layout()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUTPUT, dpi=180)
    print(f'output={OUTPUT} visual_samples={visual.sum()} '
          f'final_samples={final.sum()} contact_s={contact_utc - START_UTC:.2f}')
    for label, series, valid in (
            ('velocity_north', velocity_north_error, visual),
            ('velocity_east', velocity_east_error, visual),
            ('altitude', altitude_error, visual),
            ('final_xy', lateral_error, final)):
        values = series[valid]
        values = values[np.isfinite(values)]
        if len(values):
            print(f'{label} rmse={np.sqrt(np.mean(values ** 2)):.3f} '
                  f'max_abs={np.max(np.abs(values)):.3f} n={len(values)}')


if __name__ == '__main__':
    main()
