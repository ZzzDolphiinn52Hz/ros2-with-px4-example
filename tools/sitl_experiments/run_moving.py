#!/usr/bin/env python3
"""Fly moving-UGV landing trials in PX4/Gazebo SITL and record them.

SIMULATION ONLY. This script plays the operator: it arms the *simulated*
vehicle, takes off, requests Offboard and calls the follower services, so it
refuses to run without ``--sim-auto-arm``. It talks to PX4 only through the
SITL ``px4-commander`` client and the same ROS services an operator uses. ROS
uses its own domain (57) and Gazebo its own loopback partition, so the batch
does not share topics with the hand-run profiles (42) or a vehicle (0).

Run it through ``./uavcup sim-moving-experiments`` which sources ROS first.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time

WORKSPACE = Path(__file__).resolve().parents[2]
PX4_DIR = Path(os.environ.get(
    'PX4_AUTOPILOT_DIR',
    Path.home() / 'Documents/px4-myself/firmware/PX4-Autopilot'))
PX4_BUILD = PX4_DIR / 'build/px4_sitl_default'
WORLD = 'aruco_moving_landing'
AGENT_PORT = '8891'
ISOLATION = {
    'ROS_DOMAIN_ID': '57',
    'ROS_LOCALHOST_ONLY': '0',
    'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
    'GZ_IP': '127.0.0.1',
    'GZ_PARTITION': f'uavcup_exp_{os.getpid()}',
}
os.environ.update(ISOLATION)

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from gz.msgs10.image_pb2 import Image as GzImage  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus  # noqa: E402
from rclpy.qos import (  # noqa: E402
    QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy)
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402

# Gazebo reports the x500 model origin, which sits 13 mm below its skids, so a
# vehicle resting on the 0.30 m deck reads this height.
REST_Z_M = 0.29


class TrialError(RuntimeError):
    pass


class Processes:
    """Only processes started here are ever signalled."""

    def __init__(self, log_dir: Path):
        self.log_dir = log_dir
        self.items = []

    def start(self, name, command, env=None, cwd=None):
        log = open(self.log_dir / f'{name}.log', 'w')
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=cwd,
            stdin=subprocess.DEVNULL, start_new_session=True)
        self.items.append((name, process, log))
        return process

    def stop(self):
        for sig, wait in ((signal.SIGINT, 6.0), (signal.SIGKILL, 3.0)):
            for _, process, _ in self.items:
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    pass
            end = time.monotonic() + wait
            for _, process, _ in self.items:
                try:
                    process.wait(max(0.1, end - time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass
        for _, _, log in self.items:
            log.close()
        self.items = []


class Video:
    """Encode a Gazebo camera into H.264 and keep the latest frame."""

    def __init__(self, gz_node, topic, path: Path, fps=15):
        self.path, self.fps = path, fps
        self.process = None
        self.frame = None
        self.enabled = True
        self.topic, self.node = topic, gz_node
        gz_node.subscribe(GzImage, topic, self._on_image)

    def _on_image(self, message):
        if not self.enabled:
            return
        self.frame = (message.width, message.height, bytes(message.data))
        if self.process is None:
            self.process = subprocess.Popen(
                ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo',
                 '-pix_fmt', 'rgb24', '-s',
                 f'{message.width}x{message.height}', '-r', str(self.fps),
                 '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast',
                 '-crf', '26', '-pix_fmt', 'yuv420p', str(self.path)],
                stdin=subprocess.PIPE, start_new_session=True)
        try:
            self.process.stdin.write(self.frame[2])
        except (BrokenPipeError, ValueError):
            pass

    def snapshot(self, path: Path):
        if self.frame is None:
            return
        width, height, data = self.frame
        subprocess.run(
            ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo',
             '-pix_fmt', 'rgb24', '-s', f'{width}x{height}', '-i', '-',
             '-frames:v', '1', str(path)], input=data, check=False)

    def close(self):
        self.enabled = False
        self.node.unsubscribe(self.topic)
        time.sleep(0.3)
        if self.process is not None:
            self.process.stdin.close()
            self.process.wait(20)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder:
    """ROS side of one trial: latest values, logs and operator services."""

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('sitl_experiment_operator')
        px4_qos = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.sim_time = None
        self.local = None
        self.status = None
        self.platform = None
        self.vehicle = None
        self.estimate = None
        self.follow_state = 'idle'
        self.diag = {}
        self.rows = []
        self.measurements = []
        self.events = []
        self.logging = False
        sub = self.node.create_subscription
        sub(Clock, '/uav/sim/clock', self._on_clock, 10)
        sub(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            lambda m: setattr(self, 'local', m), px4_qos)
        sub(VehicleStatus, '/fmu/out/vehicle_status_v1',
            lambda m: setattr(self, 'status', m), px4_qos)
        sub(PoseStamped, '/uav/sim/truth/platform',
            lambda m: setattr(self, 'platform', m), 10)
        sub(PoseStamped, '/uav/sim/truth/vehicle', self._on_vehicle_truth, 10)
        sub(Odometry, '/uav/aruco/target_estimate',
            lambda m: setattr(self, 'estimate', m), 10)
        sub(String, '/uav/aruco/follow_state', self._on_follow_state, 10)
        sub(DiagnosticArray, '/uav/aruco/follow_status', self._on_diag, 10)
        sub(PoseStamped, '/uav/aruco/target_measurement',
            self._on_measurement, 50)
        self.command = Twist()
        sub(Twist, '/aruco_land/cmd_vel',
            lambda m: setattr(self, 'command', m), 10)
        self.cmd = self.node.create_publisher(Twist, '/aruco_land/cmd_vel', 10)
        self._clients = {}

    # -- subscriptions ------------------------------------------------
    def _on_clock(self, message):
        self.sim_time = message.clock.sec + message.clock.nanosec * 1e-9

    def _on_follow_state(self, message):
        if message.data != self.follow_state:
            self.follow_state = message.data
            self.event(f'follow_{message.data}')

    def _on_diag(self, message):
        self.diag = {v.key: v.value for v in message.status[0].values}

    def _on_measurement(self, message):
        if not self.logging:
            return
        stamp = message.header.stamp
        self.measurements.append((
            stamp.sec + stamp.nanosec * 1e-9,
            message.pose.position.x, message.pose.position.y,
            message.pose.position.z, int(message.pose.orientation.x),
            message.pose.orientation.w))

    def _on_vehicle_truth(self, message):
        self.vehicle = message
        if not (self.logging and self.platform and self.local):
            return
        v, p = message.pose, self.platform.pose
        stamp = message.header.stamp
        row = {
            't': stamp.sec + stamp.nanosec * 1e-9,
            'ugv_x': p.position.x, 'ugv_y': p.position.y,
            'ugv_yaw': yaw_of(p.orientation),
            'uav_x': v.position.x, 'uav_y': v.position.y,
            'uav_z': v.position.z, 'uav_yaw': yaw_of(v.orientation),
            'n': self.local.x, 'e': self.local.y, 'd': self.local.z,
            'vn': self.local.vx, 've': self.local.vy, 'vd': self.local.vz,
            'est_n': math.nan, 'est_e': math.nan,
            'est_vn': math.nan, 'est_ve': math.nan,
            'cmd_forward': self.command.linear.x,
            'cmd_left': self.command.linear.y,
            'cmd_up': self.command.linear.z,
            'state': self.follow_state,
            'armed': int(bool(self.status) and self.status.arming_state == 2),
        }
        if self.estimate is not None:
            est = self.estimate
            age = row['t'] - (est.header.stamp.sec
                              + est.header.stamp.nanosec * 1e-9)
            if abs(age) < 0.2:
                row.update(
                    est_n=est.pose.pose.position.x,
                    est_e=est.pose.pose.position.y,
                    est_vn=est.twist.twist.linear.x,
                    est_ve=est.twist.twist.linear.y)
        self.rows.append(row)

    # -- operator helpers ----------------------------------------------
    def event(self, name):
        self.events.append((self.sim_time, name))
        print(f'    [{self.sim_time or 0:7.2f}] {name}', flush=True)

    def spin(self, seconds=0.05):
        end = time.monotonic() + seconds
        while True:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if time.monotonic() >= end:
                return

    def wait(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin()
            if condition():
                return
        raise TrialError(f'timeout waiting for {what}')

    def sim_sleep(self, seconds):
        start = self.sim_time
        self.wait(lambda: self.sim_time - start >= seconds,
                  seconds * 5 + 20, f'{seconds} s of simulation time')

    def call(self, name, srv_type=Trigger, data=None):
        client = self._clients.get(name)
        if client is None:
            client = self.node.create_client(srv_type, name)
            self._clients[name] = client
        if not client.wait_for_service(timeout_sec=20):
            raise TrialError(f'service {name} is not available')
        request = srv_type.Request()
        if data is not None:
            request.data = data
        future = client.call_async(request)
        self.wait(future.done, 10, f'reply from {name}')
        result = future.result()
        if not result.success:
            raise TrialError(f'{name} refused: {result.message}')

    def fly_to(self, north, east, timeout=25.0):
        """Operator approach to a point, through the same cmd_vel path."""
        end = time.monotonic() + timeout
        settled = None
        while time.monotonic() < end:
            self.spin(0.05)
            dn, de = north - self.local.x, east - self.local.y
            vn, ve = 0.8 * dn, 0.8 * de
            speed = math.hypot(vn, ve)
            if speed > 0.6:
                vn, ve = vn * 0.6 / speed, ve * 0.6 / speed
            heading = self.local.heading
            twist = Twist()
            twist.linear.x = math.cos(heading) * vn + math.sin(heading) * ve
            twist.linear.y = math.sin(heading) * vn - math.cos(heading) * ve
            self.cmd.publish(twist)
            if math.hypot(dn, de) < 0.15:
                settled = settled or time.monotonic()
                if time.monotonic() - settled > 1.0:
                    return
            else:
                settled = None
        raise TrialError('approach to the UGV timed out')

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()


def gz_environment():
    script = PX4_BUILD / 'rootfs/gz_env.sh'
    output = subprocess.check_output(
        ['bash', '-c', f'source "{script}" && env -0'], env=dict(os.environ))
    env = dict(item.split('=', 1)
               for item in output.decode().split('\0') if '=' in item)
    sim = WORKSPACE / 'src/px4_uavcup_simulation'
    env['GZ_SIM_RESOURCE_PATH'] = (
        f"{sim / 'models'}:{sim / 'worlds'}:{env['GZ_SIM_RESOURCE_PATH']}")
    return env


def px4_command(*words):
    subprocess.run([str(PX4_BUILD / 'bin' / f'px4-{words[0]}'), *words[1:]],
                   check=False, stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL, timeout=10)


def refuse_if_busy():
    for pattern in ('gz sim', 'bin/px4( |$)', 'MicroXRCEAgent udp4 -p ' + AGENT_PORT):
        found = subprocess.run(['pgrep', '-f', pattern],
                               capture_output=True, text=True).stdout.split()
        found = [pid for pid in found if int(pid) != os.getpid()]
        if found:
            raise SystemExit(
                f'another simulation is running ({pattern!r}, pid {found}); '
                'stop it first')


def run_trial(spec, directory: Path, video: bool):
    """One takeoff, follow and landing. Returns the result dictionary."""
    directory.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='px4_exp_'))
    processes = Processes(directory)
    recorder = None
    videos = {}
    result = dict(spec, success=False, failure='')
    env = gz_environment()
    wall_start = time.monotonic()
    try:
        processes.start('gazebo', [
            'gz', 'sim', '-r', '-s', '-v1',
            str(WORKSPACE / 'src/px4_uavcup_simulation/worlds' / f'{WORLD}.sdf')],
            env=env)
        processes.start('agent', ['MicroXRCEAgent', 'udp4', '-p', AGENT_PORT],
                        env=env)
        time.sleep(3.0)
        px4_env = dict(
            env, PX4_GZ_STANDALONE='1', PX4_SYS_AUTOSTART='4001',
            PX4_GZ_WORLD=WORLD, PX4_GZ_MODEL_NAME='x500_uavcup_aruco',
            PX4_UXRCE_DDS_PORT=AGENT_PORT,
            # No RC or ground station exists in this headless run.
            PX4_PARAM_COM_RC_IN_MODE='4',
            PX4_PARAM_MIS_TAKEOFF_ALT='2.5', PX4_PARAM_COM_DISARM_PRFLT='-1')
        processes.start(
            'px4', [str(PX4_BUILD / 'bin/px4'), '-d', str(PX4_BUILD / 'etc'),
                    '-w', str(work)], env=px4_env, cwd=str(work))
        processes.start('stack', [
            'ros2', 'launch', 'px4_uavcup_simulation',
            'sim_aruco_moving.launch.py',
            f"filter_model:={spec['filter']}",
            f"platform_speed:={spec['speed']}",
            f"platform_path:={spec['path']}"], env=env)

        recorder = Recorder()
        gz_node = GzNode()
        if video:
            videos['deck'] = Video(
                gz_node, '/video/deck_camera', directory / 'chase.mp4')
            videos['down'] = Video(
                gz_node, '/camera/down/image_raw', directory / 'onboard.mp4')

        def snapshot(name):
            for key, item in videos.items():
                item.snapshot(directory / f'{key}_{name}.png')

        needed = ('sim_time', 'local', 'platform', 'status')
        try:
            recorder.wait(lambda: all(
                getattr(recorder, n) is not None for n in needed),
                90, 'simulation topics')
        except TrialError:
            missing = [n for n in needed if getattr(recorder, n) is None]
            raise TrialError(f'no data from: {missing}') from None
        # Set after boot: the airframe default would override an early value.
        px4_command('param', 'set', 'NAV_DLL_ACT', '0')
        for name, value in spec['px4_params'].items():
            px4_command('param', 'set', name, str(value))
        recorder.wait(lambda: recorder.local.xy_valid and recorder.local.z_valid
                      and recorder.status.pre_flight_checks_pass,
                      90, 'PX4 preflight checks')
        recorder.sim_sleep(3.0)
        recorder.event('arm_and_takeoff')
        for _ in range(3):
            px4_command('commander', 'takeoff')
            try:
                recorder.wait(lambda: recorder.status.arming_state == 2, 8,
                              'arming')
                break
            except TrialError:
                px4_command('commander', 'arm')
        recorder.wait(lambda: -recorder.local.z > 2.3
                      and abs(recorder.local.vz) < 0.1, 45, 'takeoff')

        recorder.call('/cmd_vel_to_px4/enable', SetBool, True)
        recorder.sim_sleep(1.0)
        recorder.call('/cmd_vel_to_px4/request_offboard')
        recorder.wait(lambda: recorder.status.nav_state == 14, 10, 'Offboard')
        # UGV starts 2 m east of the takeoff point.
        recorder.fly_to(0.0, 2.0)

        recorder.logging = True
        recorder.call('/aruco_follow/enable', SetBool, True)
        recorder.call('/aruco_follow/start_following')
        recorder.wait(lambda: recorder.follow_state == 'tracking', 25,
                      'target tracking')
        recorder.sim_sleep(2.0)
        recorder.call('/platform_driver/start')
        recorder.event('ugv_start')
        recorder.sim_sleep(spec['follow_s'])
        snapshot('follow')
        # The operator asks to land only while the target is being tracked.
        try:
            recorder.wait(lambda: recorder.follow_state == 'tracking', 30,
                          'tracking before landing')
        except TrialError:
            raise TrialError('target lost while following') from None
        recorder.call('/aruco_follow/start_landing')
        recorder.event('landing_requested')

        taken = set()
        landing_start = recorder.sim_time
        deadline = time.monotonic() + 180
        while recorder.follow_state != 'landed':
            recorder.spin()
            state = recorder.follow_state
            if state in ('commit', 'touchdown') and state not in taken:
                taken.add(state)
                snapshot(state)
            if state == 'idle':
                raise TrialError('follower stopped before landing')
            if recorder.sim_time - landing_start > 45:
                raise TrialError('not landed within 45 s')
            if time.monotonic() > deadline:
                raise TrialError('simulation too slow')
        recorder.event('landed')
        recorder.sim_sleep(3.0)
        snapshot('landed')
        if not on_deck(recorder):
            raise TrialError('vehicle is not on the deck after landing')
        result['success'] = True
    except (TrialError, subprocess.SubprocessError) as error:
        result['failure'] = str(error)
        print(f'    FAILED: {error}', flush=True)
        for item in videos.values():
            item.snapshot(directory / f'{item.path.stem}_failure.png')
    finally:
        if recorder is not None:
            try:
                recorder.call('/platform_driver/stop')
            except (TrialError, Exception):  # noqa: BLE001 - teardown
                pass
        for item in videos.values():
            try:
                item.close()
            except Exception:  # noqa: BLE001 - teardown
                pass
        if recorder is not None:
            write_logs(recorder, directory)
            result.update(metrics(recorder))
            result['wall_s'] = round(time.monotonic() - wall_start, 1)
            recorder.close()
        processes.stop()
        shutil.rmtree(work, ignore_errors=True)
    (directory / 'result.json').write_text(json.dumps(result, indent=2))
    return result


def on_deck(recorder):
    offset = deck_offset(recorder.vehicle.pose, recorder.platform.pose)
    height = recorder.vehicle.pose.position.z
    return (abs(offset[0]) < 0.6 and abs(offset[1]) < 0.5
            and abs(height - REST_Z_M) < 0.08)


def deck_offset(vehicle, platform):
    """Vehicle position in the UGV frame (forward, left)."""
    yaw = yaw_of(platform.orientation)
    dx = vehicle.position.x - platform.position.x
    dy = vehicle.position.y - platform.position.y
    return (math.cos(yaw) * dx + math.sin(yaw) * dy,
            -math.sin(yaw) * dx + math.cos(yaw) * dy)


def write_logs(recorder, directory: Path):
    if recorder.rows:
        with open(directory / 'timeseries.csv', 'w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(recorder.rows[0]))
            writer.writeheader()
            writer.writerows(recorder.rows)
    with open(directory / 'measurements.csv', 'w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['t', 'n', 'e', 'd', 'marker_id', 'std'])
        writer.writerows(recorder.measurements)
    with open(directory / 'events.csv', 'w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['t', 'event'])
        writer.writerows(recorder.events)


def metrics(recorder):
    """Score one trial against Gazebo ground truth."""
    rows = recorder.rows
    events = {}
    for t, name in recorder.events:
        events.setdefault(name, t)
    out = {}
    if len(rows) < 20:
        return out
    t = np.array([r['t'] for r in rows])
    order = np.concatenate([[True], np.diff(t) > 0])
    rows = [r for r, keep in zip(rows, order) if keep]
    column = {k: np.array([r[k] for r in rows]) for k in rows[0] if k != 'state'}
    t = column['t']
    # Truth is ENU; PX4 local is NED: north = +y, east = +x.
    rel_n = column['ugv_y'] - column['uav_y']
    rel_e = column['ugv_x'] - column['uav_x']
    error = np.hypot(rel_n, rel_e)

    def velocity(values):
        span = 10
        result = np.zeros_like(values)
        result[span:-span] = (
            (values[2 * span:] - values[:-2 * span])
            / (t[2 * span:] - t[:-2 * span]))
        return result

    ugv_vn, ugv_ve = velocity(column['ugv_y']), velocity(column['ugv_x'])
    start = events.get('ugv_start')
    land = events.get('landing_requested')
    if start is not None:
        follow = (t >= start) & (t <= (land or t[-1]))
        if follow.any():
            out['follow_rmse_m'] = float(np.sqrt(np.mean(error[follow] ** 2)))
            out['follow_max_m'] = float(error[follow].max())
    if start is not None:
        flying = (t >= start) & (t <= (events.get('follow_touchdown') or t[-1]))
        valid = flying & np.isfinite(column['est_n'])
        if valid.any():
            est_rel_n = column['est_n'] - column['n']
            est_rel_e = column['est_e'] - column['e']
            out['estimate_pos_rmse_m'] = float(np.sqrt(np.mean(
                (est_rel_n - rel_n)[valid] ** 2
                + (est_rel_e - rel_e)[valid] ** 2)))
            out['estimate_vel_rmse_m_s'] = float(np.sqrt(np.mean(
                (column['est_vn'] - ugv_vn)[valid] ** 2
                + (column['est_ve'] - ugv_ve)[valid] ** 2)))
    disarmed = events.get('follow_landed', events.get('landed'))
    if land is not None and disarmed is not None:
        # A leg may rest on the package, so take the height the vehicle
        # settled at in this trial rather than the flat-deck value.
        rest_z = float(np.median(column['uav_z'][t >= disarmed]))
        contact = (t >= land) & (column['uav_z'] <= rest_z + 0.015)
        out['rest_height_m'] = rest_z
        if contact.any():
            i = int(np.argmax(contact))
            before = (t >= t[i] - 0.15) & (t < t[i])
            vehicle = SimplePose(column, i, 'uav')
            platform = SimplePose(column, i, 'ugv')
            forward, left = deck_offset(vehicle, platform)
            out['touchdown_time_s'] = float(t[i] - land)
            out['touchdown_offset_m'] = float(math.hypot(forward, left))
            out['touchdown_offset_forward_m'] = float(forward)
            out['touchdown_offset_left_m'] = float(left)
            if before.any():
                uav_vx = velocity(column['uav_x'])
                uav_vy = velocity(column['uav_y'])
                uav_vz = velocity(column['uav_z'])
                out['touchdown_rel_speed_m_s'] = float(np.mean(np.hypot(
                    uav_vx[before] - ugv_ve[before],
                    uav_vy[before] - ugv_vn[before])))
                out['touchdown_sink_m_s'] = float(-np.mean(uav_vz[before]))
            final = len(t) - 1
            forward_end, left_end = deck_offset(
                SimplePose(column, final, 'uav'),
                SimplePose(column, final, 'ugv'))
            out['final_offset_m'] = float(math.hypot(forward_end, left_end))
    out['landing_aborts'] = int(recorder.diag.get('landing_aborts', 0) or 0)
    return out


class SimplePose:
    """Enough of geometry_msgs/Pose for deck_offset from logged columns."""

    def __init__(self, column, index, prefix):
        yaw = column[f'{prefix}_yaw'][index]
        self.position = argparse.Namespace(
            x=column[f'{prefix}_x'][index], y=column[f'{prefix}_y'][index])
        self.orientation = argparse.Namespace(
            x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


# A stiffer horizontal velocity loop than the x500 default (1.8) so the
# vehicle keeps up with a UGV that turns.
FOLLOW_TUNE = {'MPC_XY_VEL_P_ACC': 3.0}

SCENARIOS = {
    'static': ('straight', 0.0),
    'line05': ('straight', 0.5),
    'line10': ('straight', 1.0),
    'line15': ('straight', 1.5),
    'turn05': ('loop', 0.5),
    'turn10': ('loop', 1.0),
    'turn15': ('loop', 1.5),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--sim-auto-arm', action='store_true',
                        help='required: allow arming the SIMULATED vehicle')
    parser.add_argument('--scenarios', default=','.join(SCENARIOS))
    parser.add_argument('--filters', default='none,cv,ctrv')
    parser.add_argument('--trials', type=int, default=5)
    parser.add_argument('--follow-seconds', type=float, default=10.0)
    parser.add_argument(
        '--px4-param', action='append', default=[], metavar='NAME=VALUE',
        help='extra PX4 parameter, on top of the follow tune')
    parser.add_argument('--video-trials', type=int, default=1,
                        help='record video for the first N trials of each case')
    parser.add_argument('--output', default=str(
        WORKSPACE / 'artifacts/moving_platform/runs'))
    parser.add_argument('--redo', action='store_true',
                        help='run trials that already have a result')
    args = parser.parse_args()
    if not args.sim_auto_arm:
        raise SystemExit(
            'This arms a simulated vehicle. Re-run with --sim-auto-arm.')
    scenarios = args.scenarios.split(',')
    filters = args.filters.split(',')
    unknown = set(scenarios) - set(SCENARIOS)
    if unknown or set(filters) - {'none', 'cv', 'ctrv'}:
        raise SystemExit(f'unknown scenario or filter: {unknown or filters}')
    if not (PX4_BUILD / 'bin/px4').exists():
        raise SystemExit(f'PX4 SITL build not found under {PX4_DIR}')
    refuse_if_busy()
    output = Path(args.output)
    px4_params = dict(FOLLOW_TUNE)
    px4_params.update(item.split('=', 1) for item in args.px4_param)
    # Interleave cases so a partial run still covers every case.
    cases = [(n, s, f) for n in range(1, args.trials + 1)
             for s in scenarios for f in filters]
    for index, (number, scenario, filter_model) in enumerate(cases, 1):
        directory = output / f'{scenario}_{filter_model}_{number:02d}'
        if (directory / 'result.json').exists() and not args.redo:
            continue
        path, speed = SCENARIOS[scenario]
        print(f'[{index}/{len(cases)}] {directory.name}', flush=True)
        if shutil.disk_usage(WORKSPACE).free < 1.5e9:
            raise SystemExit('less than 1.5 GB free; stopping')
        result = run_trial(
            {'scenario': scenario, 'path': path, 'speed': speed,
             'filter': filter_model, 'trial': number,
             'follow_s': args.follow_seconds, 'px4_params': px4_params},
            directory, video=number <= args.video_trials)
        keys = ('success', 'follow_rmse_m', 'touchdown_offset_m',
                'touchdown_rel_speed_m_s', 'wall_s')
        print('    ' + '  '.join(
            f'{k}={result[k]:.3f}' if isinstance(result.get(k), float)
            else f'{k}={result.get(k)}' for k in keys), flush=True)
        time.sleep(2.0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
