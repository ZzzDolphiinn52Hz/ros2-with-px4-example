#!/usr/bin/env python3
"""Record a manual moving-UGV SITL run to CSV (read-only, publishes nothing).

Run it while the follower is tracking, for example:

    ./uavcup sim-moving-record --seconds 60

Columns match the batch trials: Gazebo ground truth of the UGV and the drone
(ENU, metres), PX4 local position and velocity (NED), the filter estimate of
the UGV (NED), the follower command and the follower state.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from rclpy.qos import (
    QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy)
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


COLUMNS = [
    't', 'ugv_x', 'ugv_y', 'ugv_yaw', 'uav_x', 'uav_y', 'uav_z', 'uav_yaw',
    'n', 'e', 'd', 'vn', 've', 'vd', 'est_n', 'est_e', 'est_vn', 'est_ve',
    'cmd_forward', 'cmd_left', 'cmd_up', 'state']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=60.0,
                        help='simulation seconds to record')
    parser.add_argument('--output', type=Path, required=True,
                        help='CSV file to write')
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('live_recorder')
    px4_qos = QoSProfile(
        depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
    latest = {'local': None, 'platform': None, 'estimate': None,
              'command': Twist(), 'state': 'unknown', 'clock': None}
    rows = []

    def on_vehicle(message):
        if not (latest['platform'] and latest['local']):
            return
        t = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        p, v, loc = latest['platform'].pose, message.pose, latest['local']
        row = {
            't': t, 'ugv_x': p.position.x, 'ugv_y': p.position.y,
            'ugv_yaw': yaw_of(p.orientation),
            'uav_x': v.position.x, 'uav_y': v.position.y,
            'uav_z': v.position.z, 'uav_yaw': yaw_of(v.orientation),
            'n': loc.x, 'e': loc.y, 'd': loc.z,
            'vn': loc.vx, 've': loc.vy, 'vd': loc.vz,
            'est_n': math.nan, 'est_e': math.nan,
            'est_vn': math.nan, 'est_ve': math.nan,
            'cmd_forward': latest['command'].linear.x,
            'cmd_left': latest['command'].linear.y,
            'cmd_up': latest['command'].linear.z,
            'state': latest['state']}
        est = latest['estimate']
        if est is not None:
            stamp = est.header.stamp
            if abs(t - (stamp.sec + stamp.nanosec * 1e-9)) < 0.2:
                row.update(
                    est_n=est.pose.pose.position.x,
                    est_e=est.pose.pose.position.y,
                    est_vn=est.twist.twist.linear.x,
                    est_ve=est.twist.twist.linear.y)
        rows.append(row)

    sub = node.create_subscription
    sub(Clock, '/uav/sim/clock',
        lambda m: latest.update(clock=m.clock.sec + m.clock.nanosec * 1e-9),
        10)
    sub(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
        lambda m: latest.update(local=m), px4_qos)
    sub(PoseStamped, '/uav/sim/truth/platform',
        lambda m: latest.update(platform=m), 10)
    sub(PoseStamped, '/uav/sim/truth/vehicle', on_vehicle, 10)
    sub(Odometry, '/uav/aruco/target_estimate',
        lambda m: latest.update(estimate=m), 10)
    sub(Twist, '/aruco_land/cmd_vel', lambda m: latest.update(command=m), 10)
    sub(String, '/uav/aruco/follow_state',
        lambda m: latest.update(state=m.data), 10)

    print('waiting for data...', flush=True)
    start = None
    wall_end = time.monotonic() + args.seconds * 5 + 30
    while time.monotonic() < wall_end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if rows and start is None:
            start = rows[0]['t']
            print('recording', flush=True)
        if start is not None and rows[-1]['t'] - start >= args.seconds:
            break
    node.destroy_node()
    rclpy.shutdown()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    print(f'{len(rows)} rows -> {args.output}')


if __name__ == '__main__':
    main()
