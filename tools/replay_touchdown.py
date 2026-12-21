"""Replay SITL ULog pickles (from analyze_ulog.py) through TouchdownDetector.

Reports, per log:
  * ground-truth contact time vs. detector confirmation time
  * false-positive sweep: detector started at airborne Offboard times must not
    confirm while the vehicle is airborne (ground truth z < -0.03 m)

Usage (args are pickles produced by analyze_ulog.py, one per log):
    python3 tools/replay_touchdown.py <run_a.pkl> <run_b.pkl>

Latch/Land times are the ones recorded in verification.md for the 2026-12-06
runs; for other logs, edit RUNS below (or the `contact` argument) accordingly.
"""
import os
import pickle
import sys

import numpy as np

REPO_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'px4_uavcup_control')
sys.path.insert(0, os.path.abspath(REPO_SRC))
from px4_uavcup_control.landing.touchdown import TouchdownDetector  # noqa: E402

# name, latch time (s), Land/abort time (s), realistic-sweep contact time (s)
RUNS = [
    ('16:34 (09_34_09)', 117.52, 140.11, 122.07),
    ('15:52 (08_52_15)', 173.18, 189.92, 173.80),
]


def load(p):
    with open(p, 'rb') as f:
        d = pickle.load(f)
    T0 = d['T0']
    lp, gt = d['lp'], d['gt']
    return dict(t=(lp['timestamp'] - T0) / 1e6, z=lp['z'], vz=lp['vz'], vx=lp['vx'], vy=lp['vy'],
                vv=lp['v_xy_valid'].astype(bool) & lp['v_z_valid'].astype(bool),
                gt_t=(gt['timestamp'] - T0) / 1e6, gt_z=gt['z'], st=d['st'], T0=T0, pkl=p)


def run(L, t0, t1, clearance, cmd=0.05):
    det = TouchdownDetector()
    det.start(clearance, cmd)
    m = (L['t'] >= t0) & (L['t'] <= t1)
    first_cand = None
    for t, z, vz, vx, vy, vv in zip(L['t'][m], L['z'][m], L['vz'][m], L['vx'][m], L['vy'][m], L['vv'][m]):
        e = det.update(t, z, vz, vx, vy, bool(vv), cmd)
        if e.candidate and first_cand is None:
            first_cand = t
        if e.confirmed:
            return t, first_cand, e
    return None, first_cand, det.last


def gt_contact(L, after, rest_z=0.012):
    m = (L['gt_t'] > after) & (L['gt_z'] >= rest_z - 0.012)
    return L['gt_t'][np.argmax(m)]


def airborne(L, t):
    return np.interp(t, L['gt_t'], L['gt_z']) < -0.03


def commanded_down(p):
    """PX4-received descent command: vz setpoint, else smoothed d(z setpoint)/dt."""
    with open(p, 'rb') as f:
        d = pickle.load(f)
    ts = d['ts']
    tt = (ts['timestamp'] - d['T0']) / 1e6
    vz = ts['velocity[2]']
    pz = ts['position[2]']
    dz = np.gradient(np.where(np.isfinite(pz), pz, np.nan), tt)
    k = 10  # ~0.5 s moving average
    dzs = np.convolve(np.nan_to_num(dz), np.ones(k) / k, mode='same')
    cmd = np.where(np.isfinite(vz), vz, np.where(np.isfinite(pz), dzs, 0.0))
    return tt, cmd


def sweep_offboard_starts(L, name, latch, contact_guess):
    """Start detector every 0.5 s from first Offboard until contact; count airborne confirmations."""
    st = L['st']
    tst = (st['timestamp'] - L['T0']) / 1e6
    off0 = tst[st['nav_state'] == 14].min()
    starts = np.arange(off0 + 1, contact_guess - 0.5, 0.5)
    fps = []
    for s0 in starts:
        tc, _, _ = run(L, s0, contact_guess - 0.2, 0.0)
        if tc is not None and airborne(L, tc):
            fps.append((s0, tc))
    print(f'  STRESS case, constant 0.05 m/s assumed command (NOT the production command; '
          f'expected to confirm while airborne): {len(starts)} starts, {len(fps)} airborne confirmations')
    for s0, tc in fps[:5]:
        print(f'    start {s0:.1f} -> confirmed {tc:.2f}, gt_z {np.interp(tc, L["gt_t"], L["gt_z"]):.3f}')


def realistic_sweep(L, cmd_tt, cmd, contact):
    st = L['st']
    tst = (st['timestamp'] - L['T0']) / 1e6
    off0 = tst[st['nav_state'] == 14].min()
    cmd_at = lambda t: cmd[min(max(np.searchsorted(cmd_tt, t, side='right') - 1, 0), len(cmd_tt) - 1)]
    starts = np.arange(off0 + 1, contact - 0.5, 0.5)
    fps = []
    for s0 in starts:
        det = TouchdownDetector()
        det.start(0.0, 0.05)
        m = (L['t'] >= s0) & (L['t'] < contact - 0.2)
        for t, z, vz, vx, vy, vv in zip(L['t'][m], L['z'][m], L['vz'][m], L['vx'][m], L['vy'][m], L['vv'][m]):
            e = det.update(t, z, vz, vx, vy, bool(vv), float(cmd_at(t)))
            if e.confirmed:
                if airborne(L, t):
                    fps.append((s0, t))
                break
    print(f'  PX4-commanded descent sweep ({len(starts)} starts): {len(fps)} airborne confirmations')
    for s0, t in fps[:5]:
        print(f'    start {s0:.1f} -> {t:.2f} gt_z {np.interp(t, L["gt_t"], L["gt_z"]):.3f}')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    for (name, latch, end, contact_guess), pk in zip(RUNS, sys.argv[1:3]):
        L = load(pk)
        c = gt_contact(L, latch)
        print(f'== {name}: latch {latch:.2f}s, ground-truth contact {c:.2f}s, Land/abort {end:.2f}s')
        for clr in (0.0, 0.087, 0.15):
            tc, cand, e = run(L, latch, end, clr)
            print(f'  clearance {clr:.3f}: candidate {cand}, confirmed {tc} '
                  f'({"" if tc is None else f"{tc - c:+.2f}s after contact"}) '
                  f'reason={e.reason} progress={e.progress_m:.3f}')
        sweep_offboard_starts(L, name, latch, c)
        cmd_tt, cmd = commanded_down(pk)
        realistic_sweep(L, cmd_tt, cmd, contact_guess)
