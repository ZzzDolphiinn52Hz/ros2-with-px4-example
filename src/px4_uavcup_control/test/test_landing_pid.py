from pathlib import Path

import numpy as np
import pytest
import yaml

from px4_uavcup_control.landing.landing_state import (
    LandingState,
    approach_height_m,
    can_start_landing,
    can_switch_to_secondary,
    lock_state_from_frames,
    on_marker_stale,
    publishes_command,
    uses_marker,
)
from px4_uavcup_control.landing.pid import (
    DOWN_CAMERA_OPTICAL_TO_BODY_FLU,
    PidAxis,
    bounded_yaw_rate,
    camera_target_to_body_flu,
    gripper_clearance_from_marker,
    marker_yaw_error,
    ready_for_blind_descent,
    ready_for_land_handoff,
    ready_for_visual_land,
)


def test_landing_config_matches_v117_and_centred_camera_mount():
    config_path = Path(__file__).resolve().parents[1] / 'config/landing.yaml'
    with config_path.open(encoding='utf-8') as stream:
        parameters = yaml.safe_load(stream)['aruco_landing_pid'][
            'ros__parameters']
    assert parameters['local_position_topic'] == (
        '/fmu/out/vehicle_local_position_v1')
    assert parameters['camera_position_body_flu_m'] == [0.0, 0.0, 0.0]
    assert parameters['secondary_pose_topic'] == '/uav/aruco/secondary_pose'


def test_down_camera_axes_match_nose_aligned_mounting():
    # Image-top is vehicle-forward and image-right is vehicle-right.
    ahead = camera_target_to_body_flu(
        [0.0, -0.2, 1.0], DOWN_CAMERA_OPTICAL_TO_BODY_FLU)
    right = camera_target_to_body_flu(
        [0.2, 0.0, 1.0], DOWN_CAMERA_OPTICAL_TO_BODY_FLU)
    np.testing.assert_allclose(ahead, [0.2, 0.0, -1.0])
    np.testing.assert_allclose(right, [0.0, -0.2, -1.0])


def test_marker_yaw_error_tracks_printed_marker_axis_with_correct_sign():
    rotation = DOWN_CAMERA_OPTICAL_TO_BODY_FLU
    assert marker_yaw_error([0, 0, 0, 1], rotation) == pytest.approx(0)
    # In camera optical coordinates, a clockwise image rotation corresponds
    # to positive body-FLU yaw correction for the nose-aligned down camera.
    angle = 0.3
    q = [0, 0, -np.sin(angle / 2), np.cos(angle / 2)]
    assert marker_yaw_error(q, rotation) == pytest.approx(angle)
    q[2] *= -1
    assert marker_yaw_error(q, rotation) == pytest.approx(-angle)


def test_marker_yaw_rejects_missing_or_vertical_marker_axis():
    with pytest.raises(ValueError):
        marker_yaw_error([0, 0, 0, 0], DOWN_CAMERA_OPTICAL_TO_BODY_FLU)
    with pytest.raises(ValueError):
        marker_yaw_error([0, np.sin(np.pi / 4), 0, np.cos(np.pi / 4)],
                         DOWN_CAMERA_OPTICAL_TO_BODY_FLU)


def test_yaw_command_is_bounded_and_has_deadband():
    assert bounded_yaw_rate(0.02, 0.6, 0.04, 0.25) == 0.0
    assert bounded_yaw_rate(0.2, 0.6, 0.04, 0.25) == pytest.approx(0.12)
    assert bounded_yaw_rate(-2.0, 0.6, 0.04, 0.25) == pytest.approx(-0.25)
    with pytest.raises(ValueError):
        bounded_yaw_rate(float('nan'), 0.6, 0.04, 0.25)


def test_centred_camera_has_no_horizontal_lever_arm():
    camera_over_marker = camera_target_to_body_flu(
        [0.0, 0.0, 1.0],
        DOWN_CAMERA_OPTICAL_TO_BODY_FLU)

    np.testing.assert_allclose(camera_over_marker, [0.0, 0.0, -1.0])


def test_gripper_clearance_subtracts_vertical_camera_offset():
    assert gripper_clearance_from_marker(0.45, 0.15) == pytest.approx(0.30)


def test_blind_descent_gate_requires_both_height_and_alignment():
    assert ready_for_blind_descent(0.30, 0.05, 0.30, 0.08)
    assert not ready_for_blind_descent(0.31, 0.05, 0.30, 0.08)
    assert not ready_for_blind_descent(0.30, 0.09, 0.30, 0.08)


def test_px4_land_handoff_requires_measured_descent_and_time():
    assert not ready_for_land_handoff(-0.30, -0.12, 0.15, 0.5, 1.0)
    assert not ready_for_land_handoff(-0.30, -0.17, 0.15, 2.0, 1.0)
    assert ready_for_land_handoff(-0.30, -0.12, 0.15, 2.0, 1.0)
    assert not ready_for_land_handoff(-0.30, -0.31, 0.15, 2.0, 1.0)
    with pytest.raises(ValueError):
        ready_for_land_handoff(-0.30, float('nan'), 0.15, 2.0, 1.0)


def test_pi_landing_profile_matches_sitl_visual_final_descent():
    config = Path(__file__).resolve().parents[1] / 'config/landing.yaml'
    with config.open(encoding='utf-8') as stream:
        parameters = yaml.safe_load(stream)['aruco_landing_pid']['ros__parameters']
    # Controller and adapter still start disabled; no auto enable.
    assert parameters['enabled'] is False
    assert parameters['px4_land_handoff_enabled'] is True
    assert parameters['visual_land_handoff_enabled'] is True
    assert parameters['visual_land_handoff_range_m'] == 0.40
    assert parameters['visual_final_descent_timeout_s'] == 30.0
    assert parameters['secondary_switch_distance_m'] == 0.8
    assert parameters['maximum_descent_speed_m_s'] == 0.10
    assert parameters['secondary_maximum_descent_speed_m_s'] == 0.05
    assert parameters.get('capture_clock_topic', '') == ''


def test_pid_is_bounded_and_resettable():
    pid = PidAxis(1.0, 1.0, 0.0, integral_limit=0.1, output_limit=0.2)
    assert pid.update(1.0, 1.0) == pytest.approx(0.2)
    assert pid.integral == pytest.approx(0.1)
    pid.reset()
    assert pid.integral == 0.0
    assert pid.previous_error is None


def test_pid_rejects_invalid_dt():
    pid = PidAxis(1.0, 0.0, 0.0, integral_limit=1.0, output_limit=1.0)
    with pytest.raises(ValueError):
        pid.update(1.0, 0.0)


def test_marker_loss_aborts_visual_approach_but_not_blind_descent():
    assert on_marker_stale(LandingState.VISUAL_APPROACH) is LandingState.ABORT
    assert on_marker_stale(LandingState.LOCK) is LandingState.SEARCH
    assert on_marker_stale(LandingState.SEARCH) is LandingState.SEARCH
    assert on_marker_stale(
        LandingState.BLIND_FINAL_DESCENT) is LandingState.BLIND_FINAL_DESCENT
    assert on_marker_stale(LandingState.COMPLETE) is LandingState.COMPLETE


def test_lock_requires_consecutive_frames_before_visual_approach():
    assert lock_state_from_frames(0, 5) is LandingState.SEARCH
    assert lock_state_from_frames(3, 5) is LandingState.LOCK
    assert lock_state_from_frames(5, 5) is LandingState.VISUAL_APPROACH


def test_blind_descent_does_not_use_marker():
    assert uses_marker(LandingState.VISUAL_APPROACH)
    assert not uses_marker(LandingState.BLIND_FINAL_DESCENT)
    assert not uses_marker(LandingState.VISUAL_FINAL_DESCENT)
    assert not publishes_command(LandingState.IDLE)
    assert publishes_command(LandingState.ABORT)


def test_secondary_switch_requires_distance_confirmed_frames_and_freshness():
    ready = lambda distance, frames, age: can_switch_to_secondary(
        distance, 0.6, frames, 3, age, 0.35)
    assert ready(0.6, 3, 0.2)
    assert not ready(0.61, 3, 0.2)
    assert not ready(0.6, 2, 0.2)
    assert not ready(0.6, 3, 0.36)
    assert not ready(float('nan'), 3, 0.2)


def test_visual_land_gate_needs_close_aligned_id_one_pose():
    ready = lambda distance, horizontal, yaw: ready_for_visual_land(
        distance, horizontal, yaw, 0.18, 0.08, 0.12)
    assert ready(0.18, 0.08, 0.12)
    assert not ready(0.19, 0.01, 0.01)
    assert not ready(0.18, 0.09, 0.01)
    assert not ready(0.18, 0.01, -0.13)
    with pytest.raises(ValueError):
        ready(float('nan'), 0.01, 0.01)


def test_enable_and_start_are_separate_explicit_gates():
    assert not can_start_landing(False, LandingState.IDLE)
    assert can_start_landing(True, LandingState.IDLE)
    assert can_start_landing(True, LandingState.ABORT)
    assert not can_start_landing(True, LandingState.SEARCH)
    assert not can_start_landing(True, LandingState.VISUAL_APPROACH)
    assert not can_start_landing(True, LandingState.BLIND_FINAL_DESCENT)
    assert not can_start_landing(True, LandingState.VISUAL_FINAL_DESCENT)


def test_approach_height_prefers_the_higher_of_aruco_and_rangefinder():
    assert approach_height_m(0.28) == pytest.approx(0.28)
    assert approach_height_m(0.28, 0.40, True) == pytest.approx(0.40)
    assert approach_height_m(0.28, 0.20, True) == pytest.approx(0.28)
