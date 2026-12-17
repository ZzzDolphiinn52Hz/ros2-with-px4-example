import math

import numpy as np
import pytest

from px4_uavcup_control.landing.target_estimator import TargetTracker

DT = 1.0 / 15.0


def straight(t, speed=1.5):
    return np.array([2.0 + speed * t, -1.0])


def circle(t, speed=1.5, radius=2.5):
    a = speed / radius * t
    return np.array([radius * math.sin(a), radius * (1.0 - math.cos(a))])


def circle_velocity(t, speed=1.5, radius=2.5):
    a = speed / radius * t
    return speed * np.array([math.cos(a), math.sin(a)])


def feed(tracker, path, seconds, noise=0.02, seed=1):
    random = np.random.default_rng(seed)
    t = 0.0
    while t < seconds:
        tracker.update(t, path(t) + random.normal(0.0, noise, 2), 0.04)
        t += DT
    return t - DT


@pytest.mark.parametrize('model', ['cv', 'ctrv'])
def test_straight_target_velocity_and_coasting(model):
    tracker = TargetTracker(model)
    last = feed(tracker, straight, 4.0)
    now = tracker.estimate(last)
    assert np.linalg.norm(now.velocity - [1.5, 0.0]) < 0.12
    later = tracker.estimate(last + 1.0)
    assert np.linalg.norm(later.position - straight(last + 1.0)) < 0.2
    assert later.position_std_m > now.position_std_m
    assert later.age_s == pytest.approx(1.0)


def test_turn_model_beats_constant_velocity_on_a_corner():
    errors = {}
    for model in ('cv', 'ctrv'):
        totals = []
        for seed in range(10):
            tracker = TargetTracker(model)
            last = feed(tracker, circle, 6.0, seed=seed)
            totals.append(np.linalg.norm(
                tracker.estimate(last + 0.8).position - circle(last + 0.8)))
        errors[model] = float(np.mean(totals))
    assert errors['ctrv'] < 0.7 * errors['cv']


def test_cv_velocity_follows_a_turn():
    tracker = TargetTracker('cv')
    last = feed(tracker, circle, 6.0)
    assert np.linalg.norm(
        tracker.estimate(last).velocity - circle_velocity(last)) < 0.4


def test_stationary_target_has_no_drift():
    for model in ('cv', 'ctrv'):
        tracker = TargetTracker(model)
        last = feed(tracker, lambda t: np.zeros(2), 4.0)
        assert np.linalg.norm(tracker.estimate(last + 1.0).position) < 0.1


def test_single_outlier_is_rejected_but_a_moved_target_reinitializes():
    tracker = TargetTracker('cv', max_rejects=3)
    last = feed(tracker, lambda t: np.zeros(2), 3.0)
    assert not tracker.update(last + DT, [3.0, 3.0], 0.04)
    assert np.linalg.norm(tracker.estimate(last + DT).position) < 0.1
    for index in (2, 3):
        tracker.update(last + index * DT, [3.0, 3.0], 0.04)
    assert np.allclose(tracker.estimate(last + 3 * DT).position, [3.0, 3.0])


def test_none_baseline_holds_last_measurement_without_velocity():
    tracker = TargetTracker('none')
    last = feed(tracker, straight, 2.0, noise=0.0)
    estimate = tracker.estimate(last + 0.5)
    assert np.allclose(estimate.velocity, 0.0)
    assert np.allclose(estimate.position, straight(last))


def test_invalid_measurements_are_ignored():
    tracker = TargetTracker()
    assert tracker.estimate(0.0) is None
    assert not tracker.update(0.0, [math.nan, 0.0], 0.05)
    assert tracker.update(1.0, [0.0, 0.0], 0.05)
    assert not tracker.update(0.5, [0.0, 0.0], 0.05)
    with pytest.raises(ValueError):
        TargetTracker('other')
