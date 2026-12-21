import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from px4_uavcup_control.landing.follow import (
    FollowController,
    FollowState,
    History,
    LandingConfig,
    LandingPhase,
    LandingSequence,
    heading_from_quaternion_wxyz,
    ned_velocity_to_body_flu,
    next_follow_state,
    offset_marker_point,
    target_ned,
)
from px4_uavcup_control.landing.pid import DOWN_CAMERA_OPTICAL_TO_BODY_FLU
from px4_uavcup_control.landing.target_estimator import TargetTracker

LEVEL_NORTH = (1.0, 0.0, 0.0, 0.0)
CONFIG = yaml.safe_load(
    (Path(__file__).parents[1] / 'config/follow.yaml').read_text(
        encoding='utf-8'))['aruco_follow']['ros__parameters']


def tracker_from_config(model):
    return TargetTracker(model, CONFIG['filter_accel_std_m_s2'],
                         CONFIG['filter_yaw_accel_std_rad_s2'])


def controller_from_config():
    return FollowController(*(CONFIG[name] for name in (
        'kp', 'ki', 'kd', 'integral_limit_m_s', 'max_speed_m_s')))


def yaw_q(yaw):
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def project(camera_xyz, q, position=(0.0, 0.0, -1.0)):
    return target_ned(camera_xyz, DOWN_CAMERA_OPTICAL_TO_BODY_FLU,
                      (0.0, 0.0, 0.0), q, position)


def test_camera_axes_map_to_ned_for_level_vehicle():
    # Image up is the nose: a target there is north of a north-facing vehicle.
    assert np.allclose(project([0.0, -0.3, 1.0], LEVEL_NORTH), [0.3, 0.0, 0.0])
    assert np.allclose(project([0.2, 0.0, 1.0], LEVEL_NORTH), [0.0, 0.2, 0.0])
    east = yaw_q(math.pi / 2)
    assert np.allclose(project([0.0, -0.3, 1.0], east), [0.0, 0.3, 0.0])


def test_pitch_is_compensated():
    # Nose up by 10 degrees the optical axis points ahead of the vehicle.
    angle = math.radians(10.0)
    q = (math.cos(angle / 2), 0.0, math.sin(angle / 2), 0.0)
    result = project([0.0, 0.0, 1.0], q)
    assert result[0] == pytest.approx(math.sin(angle), abs=1e-6)


def test_primary_marker_offset_follows_marker_orientation():
    # Marker facing the camera, +X to image right: 180 deg about camera X.
    moved = offset_marker_point([0.0, 0.0, 1.0], (1.0, 0.0, 0.0, 0.0),
                                [0.215, 0.0, 0.05])
    assert np.allclose(moved, [0.215, 0.0, 0.95])


def test_body_velocity_round_trips_through_the_adapter_rotation():
    heading = 0.7
    forward, left = ned_velocity_to_body_flu(1.0, -0.5, heading)
    north = math.cos(heading) * forward + math.sin(heading) * left
    east = math.sin(heading) * forward - math.cos(heading) * left
    assert (north, east) == pytest.approx((1.0, -0.5))
    assert heading_from_quaternion_wxyz(yaw_q(heading)) == pytest.approx(heading)


def test_history_interpolates_and_refuses_gaps():
    history = History(keep_s=1.0, max_gap_s=0.1)
    history.push(1_000_000_000, [0.0])
    history.push(1_050_000_000, [1.0])
    history.push(1_400_000_000, [2.0])
    assert history.lookup(1_025_000_000)[0] == pytest.approx(0.5)
    assert history.lookup(1_200_000_000) is None
    assert history.lookup(900_000_000) is None
    assert history.lookup(1_450_000_000)[0] == 2.0
    assert history.lookup(1_600_000_000) is None


def step(state, confirmed=True, age=0.0, std=0.05):
    return next_follow_state(state, confirmed, age, std, 0.3, 1.5, 0.6)


def test_state_changes():
    assert step(FollowState.IDLE) is FollowState.IDLE
    assert step(FollowState.SEARCH, confirmed=False) is FollowState.SEARCH
    assert step(FollowState.SEARCH) is FollowState.TRACKING
    assert step(FollowState.TRACKING, age=0.5) is FollowState.COASTING
    assert step(FollowState.COASTING) is FollowState.TRACKING
    assert step(FollowState.COASTING, age=1.6) is FollowState.REACQUIRE
    assert step(FollowState.TRACKING, std=0.7) is FollowState.REACQUIRE
    assert step(FollowState.REACQUIRE, confirmed=False) is FollowState.REACQUIRE


def test_command_is_bounded():
    controller = FollowController(0.8, 0.1, 0.3, 0.4, 2.0)
    command = controller.update([10.0, 10.0], [1.0, 0.0], [0.0, 0.0], 0.05, True)
    assert np.linalg.norm(command) == pytest.approx(2.0)


def simulate(model, target, seconds=25.0, dropout=None, seed=0):
    """Point-mass vehicle with PX4-like velocity lag and adapter limits."""
    random = np.random.default_rng(seed)
    tracker = tracker_from_config(model)
    controller = controller_from_config()
    position = target(0.0)[0].copy()
    velocity = np.zeros(2)
    setpoint = np.zeros(2)
    dt, t, errors, next_frame = 0.02, 0.0, [], 0.0
    pending = []
    while t < seconds:
        true_position, _ = target(t)
        if t >= next_frame:
            next_frame += 1.0 / 15.0
            hidden = dropout and dropout[0] <= t < dropout[0] + dropout[1]
            if not hidden:
                pending.append(
                    (t + 0.06, t, true_position + random.normal(0, 0.02, 2)))
        while pending and pending[0][0] <= t:
            _, stamp, z = pending.pop(0)
            tracker.update(stamp, z, 0.04)
        estimate = tracker.estimate(t)
        if estimate is not None:
            feedforward = tracker.estimate(
                t + CONFIG['feedforward_lead_s']).velocity
            command = controller.update(
                estimate.position - position, feedforward, velocity, dt, True)
            change = command - setpoint
            limit = 1.5 * dt
            norm = np.linalg.norm(change)
            setpoint = setpoint + (change if norm <= limit
                                   else change * limit / norm)
        velocity += (setpoint - velocity) * dt / 0.3
        position += velocity * dt
        errors.append(float(np.linalg.norm(true_position - position)))
        t += dt
    return np.array(errors), dt


def moving_line(speed):
    def target(t):
        # 0.5 m/s^2 ramp, as the platform driver does.
        ramp = speed / 0.5
        s = 0.25 * t * t if t < ramp else 0.25 * ramp ** 2 + speed * (t - ramp)
        return np.array([s, 0.0]), None
    return target


def moving_loop(t):
    radius, speed = 2.5, 1.5
    ramp = speed / 0.5
    s = 0.25 * t * t if t < ramp else 0.25 * ramp ** 2 + speed * (t - ramp)
    return radius * np.array([math.sin(s / radius),
                              1 - math.cos(s / radius)]), None


@pytest.mark.parametrize('model', ['cv', 'ctrv'])
def test_closed_loop_stays_over_a_fast_straight_target(model):
    errors, dt = simulate(model, moving_line(1.5))
    settled = errors[int(10.0 / dt):]
    assert settled.mean() < 0.12
    assert settled.max() < 0.2


def test_closed_loop_on_a_tight_turn():
    """1.5 m/s on a 2.5 m radius: the turn model should clearly beat CV."""
    means = {}
    for model in ('cv', 'ctrv'):
        errors, dt = simulate(model, moving_loop)
        means[model] = errors[int(10.0 / dt):].mean()
    assert means['ctrv'] < 0.12
    assert means['cv'] < 0.7
    assert means['ctrv'] < 0.3 * means['cv']


def test_closed_loop_recovers_from_a_one_second_dropout():
    errors, dt = simulate('cv', moving_line(1.5), dropout=(15.0, 1.0))
    assert errors[int(15.0 / dt):int(16.5 / dt)].max() < 0.4


def test_velocity_estimate_reduces_the_lag_of_the_unfiltered_baseline():
    baseline, dt = simulate('none', moving_line(1.5))
    filtered, _ = simulate('cv', moving_line(1.5))
    start = int(10.0 / dt)
    assert filtered[start:].mean() < 0.5 * baseline[start:].mean()


def landing_step(sequence, t, height, error=0.02, relative=0.05, sink=0.3,
                 fresh=True, contact=False, landed=False):
    return sequence.update(
        t, height, error, relative, sink, fresh, contact, landed)


def test_landing_descends_only_while_aligned():
    sequence = LandingSequence(LandingConfig())
    assert landing_step(sequence, 0.0, 1.5) < 0
    # Inside the cone high up, outside it lower down.
    assert landing_step(sequence, 0.1, 1.5, error=0.25) < 0
    assert landing_step(sequence, 0.1, 1.5, error=0.4) == 0.0
    assert landing_step(sequence, 0.2, 1.5, fresh=False) == 0.0
    # Near the deck a missed detection climbs at once.
    assert landing_step(sequence, 0.25, 0.7, fresh=False) > 0
    # Low and off target: climb back.
    assert landing_step(sequence, 0.3, 0.3, error=0.3) > 0


def test_commit_needs_small_error_and_matched_speed():
    sequence = LandingSequence(LandingConfig())
    landing_step(sequence, 0.0, 0.45, relative=0.6)
    assert sequence.phase is LandingPhase.APPROACH
    landing_step(sequence, 0.1, 0.45, error=0.12)
    assert sequence.phase is LandingPhase.APPROACH
    assert landing_step(sequence, 0.2, 0.45) < 0
    assert sequence.phase is LandingPhase.COMMIT


def test_touchdown_needs_sustained_contact_near_the_deck():
    sequence = LandingSequence(LandingConfig())
    landing_step(sequence, 0.0, 0.45)
    landing_step(sequence, 0.5, 0.35, sink=0.0)  # still too high
    assert sequence.phase is LandingPhase.COMMIT
    landing_step(sequence, 1.0, 0.2, sink=0.01, fresh=False)
    assert sequence.phase is LandingPhase.COMMIT
    landing_step(sequence, 1.3, 0.2, sink=0.01, fresh=False)
    assert sequence.phase is LandingPhase.TOUCHDOWN


def test_commit_aborts_when_off_target_or_too_long():
    sequence = LandingSequence(LandingConfig())
    landing_step(sequence, 0.0, 0.45)
    assert landing_step(sequence, 0.3, 0.4, error=0.3) > 0
    assert sequence.phase is LandingPhase.APPROACH
    landing_step(sequence, 1.0, 0.45)
    assert landing_step(sequence, 6.0, 0.3) > 0
    assert sequence.aborts == 2


def test_landing_config_is_validated():
    with pytest.raises(ValueError):
        LandingSequence(LandingConfig(commit_height_m=0.2))


def test_yaml_matches_landing_defaults():
    for name, value in vars(LandingConfig()).items():
        assert CONFIG[f'landing_{name}'] == value
