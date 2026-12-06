import csv
import math
import subprocess
import time
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node

rows = []
latest = {}
start = time.monotonic()


class Recorder(Node):
    def __init__(self):
        super().__init__('pid_live_analyzer')
        self.create_subscription(PoseStamped, '/uav/aruco/target_pose', self.pose, 20)
        self.create_subscription(Twist, '/aruco_land/cmd_vel', self.cmd, 20)
        self.create_timer(0.02, self.tick)

    def pose(self, msg):
        latest.update(px=msg.pose.position.x, py=msg.pose.position.y,
                      pz=msg.pose.position.z)

    def cmd(self, msg):
        latest.update(cx=msg.linear.x, cy=msg.linear.y, cz=msg.linear.z)

    def tick(self):
        if 'px' in latest:
            rows.append([time.monotonic() - start, latest.get('px', math.nan),
                         latest.get('py', math.nan), latest.get('pz', math.nan),
                         latest.get('cx', 0.0), latest.get('cy', 0.0),
                         latest.get('cz', 0.0)])


def move(x, y):
    request = 'name: "aruco_cargo_80mm" position {x: %s y: %s z: 0.1}' % (x, y)
    subprocess.run(['gz', 'service', '-s', '/world/aruco_landing/set_pose',
                    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000', '--req', request],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


rclpy.init()
node = Recorder()
schedule = [(0, 1.0, 0.0), (6, 1.2, 0.0), (12, 1.2, 0.2),
            (18, 0.8, 0.2), (24, 0.8, -0.2), (30, 1.0, 0.0)]
next_step = 0
while time.monotonic() - start < 36 and rclpy.ok():
    elapsed = time.monotonic() - start
    if next_step < len(schedule) and elapsed >= schedule[next_step][0]:
        move(schedule[next_step][1], schedule[next_step][2])
        next_step += 1
    rclpy.spin_once(node, timeout_sec=0.02)
node.destroy_node()
rclpy.shutdown()

output = Path('artifacts/gazebo_aruco_landing/pid_step_response_20261205_live.csv')
output.parent.mkdir(parents=True, exist_ok=True)
with output.open('w', newline='') as stream:
    writer = csv.writer(stream)
    writer.writerow(['t_s', 'error_x_m', 'error_y_m', 'distance_z_m',
                     'cmd_x_mps', 'cmd_y_mps', 'cmd_z_mps'])
    writer.writerows(rows)

if rows:
    t = [row[0] for row in rows]
    figure, axes = plt.subplots(2, 1, sharex=True, figsize=(11, 7))
    axes[0].plot(t, [row[1] for row in rows], label='e_x')
    axes[0].plot(t, [row[2] for row in rows], label='e_y')
    axes[0].axhline(0, color='black', linewidth=0.6)
    axes[0].set_ylabel('tracking error (m)')
    axes[0].legend(); axes[0].grid(True)
    axes[1].plot(t, [row[4] for row in rows], label='cmd_x')
    axes[1].plot(t, [row[5] for row in rows], label='cmd_y')
    axes[1].plot(t, [row[6] for row in rows], label='cmd_z')
    axes[1].set_xlabel('time (s)'); axes[1].set_ylabel('cmd velocity (m/s)')
    axes[1].legend(); axes[1].grid(True)
    figure.tight_layout()
    figure.savefig(output.with_suffix('.png'), dpi=150)
print('samples=%d csv=%s' % (len(rows), output))
