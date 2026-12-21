from pathlib import Path
import math
import xml.etree.ElementTree as ET

import pytest

from px4_uavcup_simulation.platform_path import ramp_speed, yaw_rate

ROOT = Path(__file__).resolve().parents[1]


def test_speed_ramps_up_and_saturates():
    assert ramp_speed(0.0, 1.5, 0.5) == 0.0
    assert ramp_speed(1.0, 1.5, 0.5) == 0.5
    assert ramp_speed(10.0, 1.5, 0.5) == 1.5


def test_loop_turns_only_in_the_corners():
    assert yaw_rate(1.0, 1.0, 'loop', 3.0, 2.0) == 0.0
    assert yaw_rate(3.5, 1.0, 'loop', 3.0, 2.0) == 0.5
    assert yaw_rate(3.0 + math.pi + 1.0, 1.0, 'loop', 3.0, 2.0) == 0.0
    assert yaw_rate(100.0, 1.0, 'straight', 3.0, 2.0) == 0.0
    with pytest.raises(ValueError):
        yaw_rate(0.0, 1.0, 'circle', 3.0, 2.0)


def test_deck_carries_the_same_markers_as_the_static_target():
    deck = ET.parse(ROOT / 'models/aruco_moving_platform/model.sdf').getroot()
    sizes = {}
    poses = {}
    for marker_id in (0, 1):
        visual = deck.find(f".//visual[@name='aruco_5x5_50_id_{marker_id}']")
        sizes[marker_id] = visual.findtext('geometry/plane/size')
        poses[marker_id] = [
            float(v) for v in visual.findtext('pose').split()]
    assert sizes == {0: '0.25 0.25', 1: '0.08 0.08'}
    # Same 215 mm spacing and 48.5 mm step as follow.yaml assumes.
    assert poses[0][1] - poses[1][1] == pytest.approx(0.215)
    assert poses[1][2] - poses[0][2] == pytest.approx(0.0485)
    assert poses[0][5] == poses[1][5] == pytest.approx(-math.pi / 2)


def test_moving_launch_keeps_motion_gates_closed():
    launch = (ROOT / 'launch/sim_aruco_moving.launch.py').read_text(
        encoding='utf-8')
    assert "'enabled'" not in launch
    assert "'allow_force_disarm': True" in launch
    static = (ROOT / 'launch/sim_aruco_landing.launch.py').read_text(
        encoding='utf-8')
    assert 'allow_force_disarm' not in static
