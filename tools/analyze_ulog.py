"""Summarise a PX4 ULog for the SITL landing investigation.

Prints nav_state/arming changes, vehicle_command + ack, land_detected flag
changes and log messages, then pickles the topics needed by replay_touchdown.py.

Usage:
    python3 tools/analyze_ulog.py <log.ulg> <out.pkl>
"""
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ulog import ULog  # noqa: E402

if len(sys.argv) != 3:
    sys.exit(__doc__)

path, out_path = sys.argv[1], sys.argv[2]
u = ULog(path)
T0 = u.start


def s(t):
    return (np.asarray(t) - T0) / 1e6


st = u.get('vehicle_status')
ld = u.get('vehicle_land_detected')
ts = u.get('trajectory_setpoint')
gt = u.get('vehicle_local_position_groundtruth')
lp = u.get('vehicle_local_position')
th = u.get('vehicle_thrust_setpoint')
hte = u.get('hover_thrust_estimate')
cmd = u.get('vehicle_command')
ack = u.get('vehicle_command_ack')
lsp = u.get('vehicle_local_position_setpoint')
cm = u.get('vehicle_control_mode')

print('== nav_state / arming changes')
prev = None
for t, nav, arm in zip(st['timestamp'], st['nav_state'], st['arming_state']):
    if (nav, arm) != prev:
        print(f'{s(t):9.2f}s nav={nav} arm={arm}')
        prev = (nav, arm)

print('== vehicle_command')
for i in range(len(cmd['timestamp'])):
    print(f"{s(cmd['timestamp'][i]):9.2f}s cmd={cmd['command'][i]} p1={cmd['param1'][i]:.0f} "
          f"p2={cmd['param2'][i]:.0f} p3={cmd['param3'][i]:.0f} "
          f"src={cmd['source_system'][i]}/{cmd['source_component'][i]} ext={cmd['from_external'][i]}")

print('== ack')
for i in range(len(ack['timestamp'])):
    print(f"{s(ack['timestamp'][i]):9.2f}s cmd={ack['command'][i]} result={ack['result'][i]}")

print('== land_detected changes')
keys = ['ground_contact', 'maybe_landed', 'landed', 'in_descend', 'has_low_throttle',
        'vertical_movement', 'horizontal_movement', 'rotational_movement',
        'close_to_ground_or_skipped_check', 'at_rest']
keys = [k for k in keys if k in ld]
prev = None
for i in range(len(ld['timestamp'])):
    cur = tuple(int(ld[k][i]) for k in keys)
    if cur != prev:
        print(f"{s(ld['timestamp'][i]):9.2f}s " + ' '.join(f'{k}={v}' for k, v in zip(keys, cur)))
        prev = cur

with open(out_path, 'wb') as f:
    pickle.dump(dict(st=st, ld=ld, ts=ts, gt=gt, lp=lp, th=th, hte=hte, lsp=lsp, cm=cm, T0=T0,
                     logs=u.logs, params=u.params), f)

print('== logs')
for t, lvl, m in u.logs:
    print(f'{s(t):9.2f}s L{lvl} {m}')
