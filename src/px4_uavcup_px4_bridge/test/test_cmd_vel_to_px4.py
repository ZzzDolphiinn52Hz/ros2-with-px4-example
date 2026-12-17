import math
from pathlib import Path

import pytest
import yaml

from px4_uavcup_px4_bridge.cmd_vel_to_px4 import (
    body_flu_to_ned_velocity,
    clamp_xy,
    initial_target_z_ned,
    integrate_altitude_target,
    latched_position_velocity,
    land_request_allowed,
    offboard_setpoints_allowed,
    px4_quaternion_to_heading_ned,
    ros_up_to_ned_down,
    ros_yaw_rate_to_ned,
    slew_xy,
    vehicle_command_result_text,
)
from px4_msgs.msg import VehicleCommandAck, VehicleStatus


def test_runtime_config_uses_px4_v117_local_position_topic():
    config_path = Path(__file__).resolve().parents[1] / 'config/px4_bridge.yaml'
    with config_path.open(encoding='utf-8') as stream:
        parameters = yaml.safe_load(stream)['cmd_vel_to_px4'][
            'ros__parameters']
    assert parameters['local_position_topic'] == (
        '/fmu/out/vehicle_local_position_v1')


def test_forward_at_north_heading_becomes_north_velocity():
    north, east = body_flu_to_ned_velocity(0.4, 0.0, 0.0)
    assert north == pytest.approx(0.4)
    assert east == pytest.approx(0.0, abs=1e-12)


def test_forward_at_east_heading_becomes_east_velocity():
    north, east = body_flu_to_ned_velocity(0.4, 0.0, math.pi / 2.0)
    assert north == pytest.approx(0.0, abs=1e-12)
    assert east == pytest.approx(0.4)


def test_ros_left_at_north_heading_becomes_west_velocity():
    north, east = body_flu_to_ned_velocity(0.0, 0.3, 0.0)
    assert north == pytest.approx(0.0, abs=1e-12)
    assert east == pytest.approx(-0.3)


def test_ros_positive_yaw_rate_changes_sign_for_ned():
    assert ros_yaw_rate_to_ned(0.25) == pytest.approx(-0.25)


@pytest.mark.parametrize('heading', [0.0, 0.7, math.pi / 2.0, -2.4])
def test_px4_attitude_quaternion_yields_ned_heading(heading):
    q = [math.cos(heading / 2.0), 0.0, 0.0, math.sin(heading / 2.0)]
    assert px4_quaternion_to_heading_ned(q) == pytest.approx(heading)


def test_px4_attitude_heading_rejects_zero_quaternion():
    with pytest.raises(ValueError):
        px4_quaternion_to_heading_ned([0.0, 0.0, 0.0, 0.0])


def test_vehicle_command_result_has_readable_name():
    assert vehicle_command_result_text(
        VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
    ) == 'ACCEPTED'
    assert vehicle_command_result_text(99) == 'UNKNOWN(99)'


def test_clamp_xy_preserves_direction():
    x, y = clamp_xy(3.0, 4.0, 0.5)
    assert x == pytest.approx(0.3)
    assert y == pytest.approx(0.4)


def test_slew_xy_limits_vector_delta():
    x, y = slew_xy(0.0, 0.0, 0.3, 0.4, 0.1)
    assert x == pytest.approx(0.06)
    assert y == pytest.approx(0.08)


def test_slew_xy_reaches_near_target_without_overshoot():
    assert slew_xy(0.0, 0.0, 0.03, 0.04, 0.1) == pytest.approx((0.03, 0.04))


def test_negative_ros_up_velocity_descends_in_ned():
    target = integrate_altitude_target(-0.7, -0.2, 0.5, 0.2, 3.0)
    assert target == pytest.approx(-0.6)


def test_altitude_target_stops_at_minimum_height():
    target = integrate_altitude_target(-0.21, -0.2, 1.0, 0.2, 3.0)
    assert target == pytest.approx(-0.2)


def test_enable_holds_current_ned_altitude_by_default():
    assert initial_target_z_ned(-0.93, 0.7, True) == pytest.approx(-0.93)


def test_enable_can_use_configured_altitude_when_requested():
    assert initial_target_z_ned(-0.93, 0.7, False) == pytest.approx(-0.7)


def test_ros_up_descent_is_positive_ned_down():
    assert ros_up_to_ned_down(-0.10) == pytest.approx(0.10)


def test_latched_setpoint_holds_xy_yaw_and_uses_velocity_z():
    position, velocity, yaw = latched_position_velocity(
        1.2, -0.4, 0.5, -0.10)
    assert position[0] == pytest.approx(1.2)
    assert position[1] == pytest.approx(-0.4)
    assert math.isnan(position[2])
    assert math.isnan(velocity[0])
    assert math.isnan(velocity[1])
    assert velocity[2] == pytest.approx(0.10)
    assert yaw == pytest.approx(0.5)


def test_latched_setpoint_rejects_non_finite_values():
    with pytest.raises(ValueError):
        latched_position_velocity(math.nan, 0.0, 0.0, 0.0)


@pytest.mark.parametrize('enabled,latched,armed,nav_state,position_valid,expected', [
    (True, True, True, 14, True, True),
    (False, True, True, 14, True, False),
    (True, False, True, 14, True, False),
    (True, True, False, 14, True, False),
    (True, True, True, 2, True, False),
    (True, True, True, 14, False, False),
])
def test_land_request_requires_explicit_armed_latched_offboard(
        enabled, latched, armed, nav_state, position_valid, expected):
    assert land_request_allowed(
        enabled, latched, armed, nav_state, position_valid) is expected


@pytest.mark.parametrize('nav_state, expected', [
    (None, True),
    (VehicleStatus.NAVIGATION_STATE_POSCTL, True),
    (VehicleStatus.NAVIGATION_STATE_OFFBOARD, True),
    (VehicleStatus.NAVIGATION_STATE_AUTO_LAND, False),
])
def test_offboard_setpoints_pause_during_px4_land(nav_state, expected):
    # Regression: adapter setpoints interleaved with PX4 Land setpoints kept
    # the land detector from ever reporting landed.
    assert offboard_setpoints_allowed(nav_state) is expected


def test_force_disarm_needs_the_profile_switch_and_an_enabled_adapter():
    from pathlib import Path

    from px4_uavcup_px4_bridge.cmd_vel_to_px4 import force_disarm_allowed

    assert not force_disarm_allowed(False, True)
    assert not force_disarm_allowed(True, False)
    assert force_disarm_allowed(True, True)
    config = Path(__file__).parents[1] / 'config/px4_bridge.yaml'
    assert 'allow_force_disarm' not in config.read_text(encoding='utf-8')
