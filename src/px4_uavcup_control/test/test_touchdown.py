"""Touchdown evidence for the SITL visual final descent.

PX4 v1.17 does not report ground_contact in Offboard while the descent
setpoint is below 1.1 * LNDMC_Z_VEL_MAX. These tests pin the replacement
evidence: a sustained stall after real descent may request PX4 Land, while
airborne descent, hover, single samples, marker range alone and sensor
faults must not.
"""

import csv
import math
from pathlib import Path

import pytest

from px4_uavcup_control.landing.touchdown import (
    TouchdownConfig,
    TouchdownDetector,
)


DATA = Path(__file__).resolve().parent / 'data'
COMMAND = 0.05
RATE_HZ = 20.0


def _feed(detector, samples, command=COMMAND, marker=float('nan')):
    """Feed (t, z, vz) samples; return the first confirmation time or None."""
    for t, z, vz in samples:
        if detector.update(t, z, vz, 0.0, 0.0, True, command,
                           marker).confirmed:
            return t
    return None


def _descent_then_rest(descent_s, rest_s, speed=COMMAND, t0=0.0, z0=-0.20):
    """Ideal trace: follow the commanded descent, then stop on the ground."""
    samples = []
    steps = int((descent_s + rest_s) * RATE_HZ)
    for i in range(steps + 1):
        t = t0 + i / RATE_HZ
        moving = t - t0 < descent_s
        z = z0 + speed * min(t - t0, descent_s)
        samples.append((t, z, speed if moving else 0.0))
    return samples


def _started(clearance=0.087):
    detector = TouchdownDetector()
    detector.start(clearance, COMMAND)
    return detector


def test_stall_after_descent_confirms_only_after_persistence():
    detector = _started()
    contact_t = 3.0
    confirmed = _feed(detector, _descent_then_rest(contact_t, 6.0))
    config = detector.config
    assert confirmed is not None
    # Window must first contain only stalled samples, then persist.
    assert confirmed >= contact_t + config.window_s * (
        1.0 - config.stall_ratio) + config.confirm_s - 0.1
    assert confirmed <= contact_t + config.window_s + config.confirm_s + 0.2


def test_continuous_airborne_descent_never_confirms():
    detector = _started()
    assert _feed(detector, _descent_then_rest(20.0, 0.0)) is None
    assert detector.last.reason == 'descending'


def test_slow_but_real_descent_is_not_mistaken_for_contact():
    # PX4 following at 40% of the command is still clear vertical progress.
    detector = _started()
    trace = _descent_then_rest(15.0, 0.0, speed=0.4 * COMMAND)
    assert _feed(detector, trace) is None


def test_hover_without_measured_descent_never_confirms():
    # Airborne stall at the latch height, e.g. setpoint not followed.
    detector = _started(clearance=0.087)
    hover = [(i / RATE_HZ, -0.20 + 0.003 * math.sin(i), 0.0)
             for i in range(int(20 * RATE_HZ))]
    assert _feed(detector, hover) is None
    assert detector.last.reason == 'insufficient_descent'


def test_brief_stall_in_air_is_not_confirmed():
    detector = _started()
    trace = []
    t = 0.0
    z = -0.30
    # descend 3 s, pause 1.6 s (window fills but no persistence), descend.
    for duration, speed in ((3.0, COMMAND), (1.6, 0.0), (6.0, COMMAND)):
        for _ in range(int(duration * RATE_HZ)):
            t += 1.0 / RATE_HZ
            z += speed / RATE_HZ
            trace.append((t, z, speed))
    assert _feed(detector, trace) is None


def test_single_zero_velocity_sample_does_not_confirm():
    detector = _started()
    trace = _descent_then_rest(10.0, 0.0)
    trace[100] = (trace[100][0], trace[100][1], 0.0)
    assert _feed(detector, trace) is None


def test_no_confirmation_before_minimum_elapsed_time():
    detector = _started(clearance=0.0)
    # Already resting at latch: measured descent never reaches the floor.
    trace = _descent_then_rest(0.0, 10.0)
    assert _feed(detector, trace) is None
    detector = _started(clearance=0.0)
    trace = _descent_then_rest(0.7, 0.8)
    assert _feed(detector, trace) is None
    assert detector.last.reason in ('too_early', 'filling_window')


def test_zero_command_does_not_count_as_stalled_descent():
    detector = _started()
    trace = _descent_then_rest(3.0, 6.0)
    assert _feed(detector, trace, command=0.0) is None
    assert detector.last.reason == 'no_descent_command'


def test_invalid_velocity_or_nan_resets_candidate():
    detector = _started()
    trace = _descent_then_rest(3.0, 6.0)
    confirmed = None
    for index, (t, z, vz) in enumerate(trace):
        valid = index % 25 != 0 or t < 3.0
        evidence = detector.update(t, z, vz, 0.0, 0.0, valid, COMMAND)
        if evidence.confirmed:
            confirmed = t
            break
    # An invalid sample every 1.25 s prevents a full window plus confirm.
    assert confirmed is None
    baseline = _feed(_started(), _descent_then_rest(3.0, 8.0))
    trace = _descent_then_rest(3.0, 8.0)
    fault = next(i for i, sample in enumerate(trace)
                 if sample[0] >= baseline - 0.3)
    trace[fault] = (trace[fault][0], float('nan'), 0.0)
    delayed = _feed(_started(), trace)
    # The NaN clears the window: confirmation needs a full new window and
    # persistence after the fault, not just the remaining 0.3 s.
    assert delayed is not None
    assert delayed >= trace[fault][0] + 1.0


def test_sample_gap_restarts_window():
    detector = _started()
    trace = _descent_then_rest(3.0, 6.0)
    sparse = [sample for index, sample in enumerate(trace)
              if index % 8 == 0]  # 0.4 s spacing exceeds 0.3 s gap limit
    assert _feed(detector, sparse) is None
    assert detector.last.reason == 'sample_gap'


def test_duplicate_timestamps_are_ignored_not_reset():
    detector = _started()
    trace = _descent_then_rest(3.0, 6.0)
    doubled = [sample for sample in trace for _ in range(2)]
    assert _feed(detector, doubled) == _feed(_started(), trace)


def test_vertical_or_horizontal_motion_vetoes_contact():
    detector = _started()
    for t, z, vz in _descent_then_rest(3.0, 6.0):
        # Estimator claims a fast bounce while position stays put.
        evidence = detector.update(t, z, 0.4 if t > 4.0 else vz,
                                   0.0, 0.0, True, COMMAND)
        assert not evidence.confirmed
    assert detector.last.reason == 'vertical_motion'
    detector = _started()
    for t, z, vz in _descent_then_rest(3.0, 6.0):
        evidence = detector.update(t, z, vz, 0.5, 0.0, True, COMMAND)
        assert not evidence.confirmed
    assert detector.last.reason == 'horizontal_motion'


def test_upward_estimator_drift_on_ground_still_counts_as_stall():
    # ULog 09_34_09 shows estimated z rising ~0.12 m while Gazebo stayed on
    # the ground. Upward drift is not progress toward the commanded descent.
    detector = _started()
    trace = _descent_then_rest(3.0, 0.0)
    t, z, _ = trace[-1]
    for _ in range(int(6 * RATE_HZ)):
        t += 1.0 / RATE_HZ
        z -= 0.02 / RATE_HZ
        trace.append((t, z, -0.02))
    assert _feed(detector, trace) is not None


def test_marker_can_veto_but_not_confirm_contact():
    detector = _started()
    assert _feed(detector, _descent_then_rest(3.0, 6.0), marker=0.20) is None
    assert detector.last.reason == 'marker_shows_clearance'
    # A marker at contact height does not shortcut the stall requirement.
    detector = _started()
    assert _feed(detector, _descent_then_rest(20.0, 0.0), marker=0.0) is None
    # Missing marker (shadow) does not block PX4-position evidence.
    assert _feed(_started(), _descent_then_rest(3.0, 6.0)) is not None


def test_inactive_detector_and_restart():
    detector = TouchdownDetector()
    assert detector.update(0.0, 0.0, 0.0, 0.0, 0.0, True, COMMAND).reason == (
        'inactive')
    detector.start(0.087, COMMAND)
    assert _feed(detector, _descent_then_rest(3.0, 6.0)) is not None
    detector.reset()
    assert not detector.active
    assert not detector.last.confirmed


@pytest.mark.parametrize('field, value', [
    ('window_s', 0.0),
    ('confirm_s', -1.0),
    ('stall_ratio', 1.0),
    ('min_progress_ratio', 0.0),
    ('max_sample_gap_s', 2.0),
    ('min_progress_m', float('nan')),
])
def test_invalid_configuration_is_rejected(field, value):
    with pytest.raises(ValueError):
        TouchdownDetector(TouchdownConfig(**{field: value}))
    with pytest.raises(ValueError):
        TouchdownDetector().start(0.1, 0.0)


def _load_trace(name):
    with (DATA / name).open(encoding='utf-8') as stream:
        rows = [line for line in stream if not line.startswith('#')]
    return [{key: float(value) for key, value in row.items()}
            for row in csv.DictReader(rows)]


@pytest.mark.parametrize('name, clearance, max_delay_s', [
    ('sitl_20261206_163441_final_descent.csv', 0.087, 6.0),
    ('sitl_20261206_155248_final_descent.csv', 0.0, 6.0),
])
def test_recorded_sitl_touchdowns_confirm_after_contact_not_in_air(
        name, clearance, max_delay_s):
    trace = _load_trace(name)
    detector = _started(clearance)
    contact_t = next(row['t_s'] for row in trace if row['gt_z_ned'] >= 0.0)
    confirmed_t = None
    for row in trace:
        evidence = detector.update(
            row['t_s'], row['z_ned'], row['vz_ned'], row['vx_ned'],
            row['vy_ned'], bool(row['v_valid']), COMMAND)
        if evidence.confirmed:
            confirmed_t = row['t_s']
            # Gazebo ground truth must show the vehicle resting, not flying.
            assert row['gt_z_ned'] > -0.03
            break
    assert confirmed_t is not None
    assert contact_t < confirmed_t <= contact_t + max_delay_s
