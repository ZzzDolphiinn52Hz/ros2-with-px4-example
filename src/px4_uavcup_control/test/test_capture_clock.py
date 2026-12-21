from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped, Twist
from px4_uavcup_control.landing.aruco_pid_node import ArucoLandingPidNode
from px4_uavcup_control.landing.capture_clock import CaptureClock
from px4_uavcup_control.landing.landing_state import LandingState
from px4_uavcup_control.landing.touchdown import TouchdownDetector


def test_capture_age_rejects_a_monotonically_increasing_backlog():
    clock = CaptureClock()
    assert not clock.is_fresh(999_900_000_000, 1.0, 0.35)
    clock.update(1_000_000_000_000, 1.0)
    for stamp in (801_000_000_000, 802_000_000_000):
        assert not clock.is_fresh(stamp, 1.01, 0.35)
    assert clock.is_fresh(999_900_000_000, 1.01, 0.35)
    assert not clock.is_fresh(1_000_100_000_000, 1.01, 0.35)


def test_paused_clock_and_reset_do_not_validate_frames():
    clock = CaptureClock()
    clock.update(2_000_000_000, 1.0)
    clock.update(2_000_000_000, 1.4)
    assert not clock.is_fresh(2_000_000_000, 1.4, 0.35)
    clock.update(2_100_000_000, 1.5)
    assert clock.is_fresh(2_000_000_000, 1.5, 0.35)
    clock.update(0, 1.6)
    clock.update(100_000_000, 1.7)
    assert not clock.is_fresh(100_000_000, 1.7, 0.35)


def test_pid_does_not_refresh_watchdog_on_old_or_duplicate_pose():
    pid = ArucoLandingPidNode.__new__(ArucoLandingPidNode)
    pid._state = LandingState.SEARCH
    pid._active_target_id = 0
    pid._secondary_topic = ''
    pid._marker_timeout = 0.35
    pid._last_pose_time = float('-inf')
    pid._last_capture_ns = 891_000_000_000
    pid._capture_clock = CaptureClock()
    pid._capture_clock.update(891_100_000_000, monotonic())
    pose = PoseStamped()
    for second in (692, 891):
        pose.header.stamp.sec = second
        pid._on_pose(pose)
        assert pid._last_pose_time == float('-inf')


def test_visual_handoff_starts_pid_final_descent_without_direct_land():
    pid = ArucoLandingPidNode.__new__(ArucoLandingPidNode)
    pid._state = LandingState.VISUAL_APPROACH
    pid._visual_land_enabled = True
    pid._active_target_id = 1
    pid._last_pose_time = monotonic()
    pid._secondary_fresh_s = 0.35
    pid._capture_clock = None
    pid._marker_distance = 0.17
    pid._horizontal_error = 0.02
    pid._yaw_error = 0.03
    pid._visual_land_range = 0.18
    pid._blind_alignment_radius = 0.08
    pid._blind_yaw_tolerance = 0.12
    pid._latch_future = Mock()
    pid._latch_future.done.return_value = True
    pid._latch_future.result.return_value = SimpleNamespace(success=True)
    pid._reset_controller = Mock()
    pid._secondary_maximum_descent = 0.05
    pid._gripper_clearance = 0.02
    pid._touchdown = TouchdownDetector()
    pid._blind_started_at = None
    pid._approach_substate = ''
    pid._logger = Mock()
    pid._poll_latch(monotonic())
    assert pid._state is LandingState.VISUAL_FINAL_DESCENT
    assert pid._blind_started_at is not None
    assert pid._touchdown.active


def test_visual_handoff_rejects_stale_id_one_after_latch():
    pid = ArucoLandingPidNode.__new__(ArucoLandingPidNode)
    pid._state = LandingState.VISUAL_APPROACH
    pid._visual_land_enabled = True
    pid._active_target_id = 1
    pid._last_pose_time = monotonic() - 1.0
    pid._secondary_fresh_s = 0.35
    pid._capture_clock = None
    pid._latch_future = Mock()
    pid._latch_future.done.return_value = True
    pid._latch_future.result.return_value = SimpleNamespace(success=True)
    pid._abort = Mock()
    pid._request_px4_land = Mock()
    pid._poll_latch(monotonic())
    pid._abort.assert_called_once_with(
        'fresh ID 1 pose unavailable at Land handoff')
    pid._request_px4_land.assert_not_called()


def _final_descent_pid(started_ago_s=1.0):
    """PID object in SITL visual final descent with service calls mocked."""
    pid = ArucoLandingPidNode.__new__(ArucoLandingPidNode)
    pid._state = LandingState.VISUAL_FINAL_DESCENT
    pid._enabled = True
    pid._visual_land_enabled = True
    pid._active_target_id = 1
    pid._secondary_maximum_descent = 0.05
    pid._secondary_fresh_s = 0.35
    pid._camera_to_gripper_vertical = 0.15
    pid._capture_clock = None
    pid._blind_started_at = monotonic() - started_ago_s
    pid._final_descent_timeout = 30.0
    pid._land_future = None
    pid._latch_future = None
    pid._ground_contact = False
    pid._landed = False
    pid._disarm_requested = False
    pid._command = Twist()
    pid._touchdown = TouchdownDetector()
    pid._touchdown.start(0.087, 0.05)
    pid._final_marker_clearance = float('nan')
    pid._final_marker_time = float('-inf')
    pid._land_request_reason = ''
    pid._abort_reason = ''
    pid._commands = Mock()
    pid._state_pub = Mock()
    pid._request_px4_land = Mock(
        side_effect=lambda now, reason: setattr(pid, '_land_future', Mock()))
    pid._poll_px4_land = Mock()
    pid._request_disarm_after_landed = Mock()
    pid._abort = Mock()
    pid._logger = Mock()
    return pid


def _local_position(t_s, z, vz=0.0):
    return SimpleNamespace(
        timestamp=int(t_s * 1e6), z=z, z_valid=True, vz=vz, vx=0.0, vy=0.0,
        v_z_valid=True, v_xy_valid=True)


def _drive(pid, samples):
    for t_s, z, vz in samples:
        pid._publish()  # refreshes the -0.05 m/s command
        pid._update_touchdown(_local_position(t_s, z, vz))
    pid._publish()


def test_final_descent_keeps_descending_without_evidence():
    pid = _final_descent_pid()
    _drive(pid, [(i * 0.05, -0.2 + 0.0025 * i, 0.05) for i in range(200)])
    pid._request_px4_land.assert_not_called()
    assert pid._command.linear.z == -0.05
    pid._request_disarm_after_landed.assert_not_called()


def test_final_descent_requests_land_on_stalled_descent_not_disarm():
    pid = _final_descent_pid()
    samples = [(i * 0.05, -0.2 + 0.0025 * min(i, 60),
                0.05 if i < 60 else 0.0) for i in range(200)]
    _drive(pid, samples)
    pid._request_px4_land.assert_called_once()
    assert 'touchdown' in pid._request_px4_land.call_args.args[1]
    assert pid._command.linear.z == 0.0
    pid._request_disarm_after_landed.assert_not_called()


def test_fresh_marker_with_clearance_vetoes_land_request():
    pid = _final_descent_pid()
    samples = [(i * 0.05, -0.2 + 0.0025 * min(i, 60),
                0.05 if i < 60 else 0.0) for i in range(200)]
    for t_s, z, vz in samples:
        pid._final_marker_clearance = 0.20
        pid._final_marker_time = monotonic()
        pid._publish()
        pid._update_touchdown(_local_position(t_s, z, vz))
    pid._publish()
    pid._request_px4_land.assert_not_called()
    assert pid._touchdown.last.reason == 'marker_shows_clearance'


def test_px4_ground_contact_still_requests_land_immediately():
    pid = _final_descent_pid()
    pid._ground_contact = True
    pid._publish()
    pid._request_px4_land.assert_called_once()
    assert pid._request_px4_land.call_args.args[1] == 'PX4 ground_contact'


def test_final_descent_timeout_aborts_instead_of_pushing_down_forever():
    pid = _final_descent_pid(started_ago_s=31.0)
    pid._publish()
    pid._abort.assert_called_once()
    pid._request_px4_land.assert_not_called()
