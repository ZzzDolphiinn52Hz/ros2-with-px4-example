"""Plot the latest recorded PX4 SITL PID trajectory and setpoint tracking."""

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
           'build/px4_sitl_default/rootfs/log/2026-12-05/16_03_43.ulg')
OUT = Path('artifacts/gazebo_aruco_landing')


def main():
    log = ULog(str(LOG), ['trajectory_setpoint', 'vehicle_local_position',
                          'vehicle_angular_velocity', 'vehicle_land_detected',
                          'vehicle_status'])
    boot = log.msg_info_dict['boot_time_utc_us']

    def series(name):
        data = log.get_dataset(name).data
        return data, (data['timestamp'].astype(float) + boot) / 1e6

    status, status_time = series('vehicle_status')
    offboard = np.flatnonzero((status['nav_state'] == 14)
                              & (np.r_[False, status['nav_state'][:-1] != 14]))
    if not len(offboard):
        raise RuntimeError('No Offboard transition')
    offboard_time = status_time[offboard[-1]]
    sp, sp_time = series('trajectory_setpoint')
    motion = np.hypot(np.nan_to_num(sp['velocity[0]']),
                      np.nan_to_num(sp['velocity[1]']))
    motion += np.abs(np.nan_to_num(sp['yawspeed']))
    candidates = np.flatnonzero((sp_time > offboard_time + 1)
                                & (motion > 0.05))
    if not len(candidates):
        raise RuntimeError('No PID motion after Offboard')
    start = sp_time[candidates[0]]
    land, land_time = series('vehicle_land_detected')
    touches = np.flatnonzero((land_time > start)
                             & land['landed'].astype(bool)
                             & np.r_[False, ~land['landed'][:-1].astype(bool)])
    if not len(touches):
        raise RuntimeError('No PX4 landed transition after PID start')
    end = land_time[touches[0]]
    pos, pos_time = series('vehicle_local_position')
    selected = (pos_time >= start) & (pos_time <= end)
    if not selected.any():
        raise RuntimeError('No position samples in landing interval')
    elapsed = pos_time[selected] - start
    north, east, altitude = (pos[key][selected] for key in ('x', 'y', 'z'))
    altitude = -altitude

    OUT.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(11, 7.5))
    ax = fig.add_subplot(111, projection='3d')
    ax.plot(north, east, altitude, color='steelblue', linewidth=1)
    scatter = ax.scatter(north[::8], east[::8], altitude[::8],
                         c=elapsed[::8], cmap='viridis', s=9)
    ax.scatter([north[0]], [east[0]], [altitude[0]], s=80,
               color='green', label='PID motion start')
    ax.scatter([north[-1]], [east[-1]], [altitude[-1]], s=100,
               color='red', marker='X', label='PX4 landed')
    ax.set(xlabel='North (m)', ylabel='East (m)',
           zlabel='PX4 local altitude (m)',
           title='SITL PID landing trajectory | 2026-12-05 16_03_43')
    ax.view_init(elev=22, azim=-58)
    ax.legend()
    fig.colorbar(scatter, ax=ax, shrink=0.65,
                 label='Seconds since PID motion start')
    trajectory_path = OUT / 'pid_trajectory_20261205_160343.png'
    fig.savefig(trajectory_path, dpi=180, bbox_inches='tight')
    plt.close(fig)

    window = (sp_time >= start) & (sp_time <= end)
    t = sp_time[window]
    elapsed_sp = t - start
    offboard_end_indices = np.flatnonzero(
        (status_time > start) & (status['nav_state'] != 14))
    offboard_end = (status_time[offboard_end_indices[0]]
                    if len(offboard_end_indices) else end)
    omega, omega_time = series('vehicle_angular_velocity')
    actual = {k: np.interp(t, pos_time, pos[k])
              for k in ('vx', 'vy', 'heading')}
    actual_rate = np.interp(t, omega_time, omega['xyz[2]'])
    latch = ((t < offboard_end) & np.isfinite(sp['position[0]'][window])
             & np.isfinite(sp['position[1]'][window])
             & np.isfinite(sp['yaw'][window]))
    visual = (t < offboard_end) & ~latch
    error_x = sp['velocity[0]'][window] - actual['vx']
    error_y = sp['velocity[1]'][window] - actual['vy']
    error_rate = sp['yawspeed'][window] - actual_rate
    error_heading = np.arctan2(
        np.sin(sp['yaw'][window] - actual['heading']),
        np.cos(sp['yaw'][window] - actual['heading']))
    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    axes[0].plot(elapsed_sp[visual], error_x[visual])
    axes[0].set_ylabel('North velocity error (m/s)')
    axes[1].plot(elapsed_sp[visual], error_y[visual])
    axes[1].set_ylabel('East velocity error (m/s)')
    axes[2].plot(elapsed_sp[visual], error_rate[visual])
    axes[2].set_ylabel('Yaw rate error (rad/s)')
    axes[3].plot(elapsed_sp[latch], np.degrees(error_heading[latch]))
    axes[3].set_ylabel('Latched yaw angle error (deg)')
    axes[3].set_xlabel('Seconds since PID motion start')
    for axis in axes:
        axis.axhline(0, color='gray', linewidth=0.7)
        axis.grid(True, alpha=0.3)
    fig.suptitle('PX4 setpoint tracking | visual velocity/rate, then yaw hold')
    fig.tight_layout()
    error_path = OUT / 'pid_tracking_xyz_yaw_20261205_160343.png'
    fig.savefig(error_path, dpi=180)
    plt.close(fig)
    print(f'start_utc={start:.3f} landed_utc={end:.3f} '
          f'duration_s={end-start:.2f} trajectory_samples={selected.sum()}')
    for label, values in [('north_m_s', error_x[visual]),
                          ('east_m_s', error_y[visual]),
                          ('yaw_rate_rad_s', error_rate[visual]),
                          ('latched_yaw_deg', np.degrees(error_heading[latch]))]:
        values = values[np.isfinite(values)]
        if len(values):
            print(f'{label}: rmse={np.sqrt(np.mean(values**2)):.3f} '
                  f'max_abs={np.max(np.abs(values)):.3f} n={len(values)}')
    print(trajectory_path, error_path, sep='\n')


if __name__ == '__main__':
    main()
