import ast
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_sitl_visual_land_handoff_skips_blind_descent():
    launch = PACKAGE_ROOT / 'launch/sim_aruco_landing.launch.py'
    tree = ast.parse(launch.read_text(encoding='utf-8'))
    overrides = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Dict):
            for key, value in zip(node.keys, node.values):
                if isinstance(key, ast.Constant) and isinstance(value, ast.Constant):
                    overrides[key.value] = value.value
    assert overrides['secondary_switch_distance_m'] == 0.8
    assert overrides['maximum_descent_speed_m_s'] == 0.10
    assert overrides['secondary_maximum_descent_speed_m_s'] == 0.05
    assert overrides['visual_land_handoff_enabled'] is True
    assert overrides['visual_land_handoff_range_m'] == 0.30
    assert overrides['px4_land_handoff_enabled'] is True
    assert overrides['visual_final_descent_timeout_s'] == 30.0


def _root(relative_path: str):
    return ET.parse(PACKAGE_ROOT / relative_path).getroot()


def test_down_camera_matches_imx500_contract():
    root = _root('models/x500_uavcup_aruco/model.sdf')
    sensor = root.find(".//sensor[@name='down_imx500']")
    assert sensor is not None
    assert sensor.get('type') == 'camera'
    assert sensor.findtext('topic') == '/camera/down/image_raw'
    assert sensor.findtext('camera/camera_info_topic') == (
        '/camera/down/camera_info')
    assert sensor.findtext('camera/image/width') == '640'
    assert sensor.findtext('camera/image/height') == '480'
    assert float(sensor.findtext('camera/horizontal_fov')) == 1.176
    assert float(sensor.findtext('update_rate')) == 15.0
    assert sensor.findtext('camera/optical_frame_id') == (
        'down_camera_optical_frame')

    expected = {
        'fx': 480.125104,
        'fy': 480.224260,
        'cx': 320.272190,
        'cy': 228.696135,
    }
    for key, value in expected.items():
        actual = float(sensor.findtext(f'camera/lens/intrinsics/{key}'))
        assert abs(actual - value) < 1e-6
    assert sensor.find('camera/distortion') is None

    link = root.find(".//link[@name='down_camera_link']")
    pose = [float(value) for value in link.findtext('pose').split()]
    assert pose[:3] == [0.0, 0.0, -0.09]
    assert abs(pose[4] - np.pi / 2.0) < 1e-6


def test_marker_geometry_and_texture_are_id_zero():
    root = _root('models/aruco_cargo_80mm/model.sdf')
    marker = root.find(".//visual[@name='aruco_5x5_50_id_0']")
    assert marker is not None
    size = [float(value) for value in marker.findtext(
        'geometry/plane/size').split()]
    assert size == [0.25, 0.25]
    backing = root.find(".//visual[@name='cargo_white_backing']")
    assert backing is not None
    assert backing.findtext('geometry/box/size') == '0.33 0.33 0.002'
    collision = root.find(".//collision[@name='cargo_collision']")
    assert collision.findtext('geometry/box/size') == '0.33 0.33 0.002'

    texture_path = (
        PACKAGE_ROOT / 'models/aruco_cargo_80mm/materials/textures/'
        'aruco_5x5_50_id_0.png')
    texture = cv2.imread(str(texture_path), cv2.IMREAD_GRAYSCALE)
    assert texture is not None
    assert texture.shape[0] == texture.shape[1]
    assert set(np.unique(texture)).issubset({0, 255})

    padded = cv2.copyMakeBorder(
        texture, 100, 100, 100, 100,
        cv2.BORDER_CONSTANT, value=255)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, rejected = cv2.aruco.ArucoDetector(
            dictionary).detectMarkers(padded)
    else:
        corners, ids, rejected = cv2.aruco.detectMarkers(
            padded, dictionary)
    del corners, rejected
    assert ids is not None
    assert ids.flatten().tolist() == [0]


def test_small_package_has_80mm_id_one_marker_next_to_id_zero():
    root = _root('models/aruco_cargo_80mm/model.sdf')
    collision = root.find(".//collision[@name='small_package_collision']")
    assert collision is not None
    assert collision.findtext('geometry/box/size') == '0.08 0.08 0.05'
    marker = root.find(".//visual[@name='aruco_5x5_50_id_1']")
    assert marker.findtext('geometry/plane/size') == '0.08 0.08'
    assert [float(x) for x in marker.findtext('pose').split()[:3]] == [0.215, 0, 0.051]
    image = cv2.imread(str(PACKAGE_ROOT / 'models/aruco_cargo_80mm/materials/'
                           'textures/aruco_5x5_50_id_1.png'), cv2.IMREAD_GRAYSCALE)
    assert image is not None
    padded = cv2.copyMakeBorder(image, 80, 80, 80, 80,
                                cv2.BORDER_CONSTANT, value=255)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)
    ids = cv2.aruco.detectMarkers(padded, dictionary)[1]
    assert ids is not None and ids.flatten().tolist() == [1]


def test_detector_world_contains_supported_vehicle_and_marker():
    root = _root('worlds/aruco_detector.sdf')
    world = root.find("world[@name='aruco_detector']")
    assert world is not None
    uris = [element.text for element in world.findall('.//include/uri')]
    assert 'model://x500_uavcup_aruco' in uris
    assert 'model://aruco_cargo_80mm' in uris
    stand = world.find(".//model[@name='invisible_detector_stand']")
    assert stand is not None
    assert stand.find('.//collision') is not None
    assert stand.find('.//visual') is None


def test_landing_world_starts_away_from_marker_without_support_stand():
    root = _root('worlds/aruco_landing.sdf')
    world = root.find("world[@name='aruco_landing']")
    assert world is not None
    assert world.find(".//model[@name='invisible_detector_stand']") is None

    includes = {
        include.findtext('name'): [
            float(value) for value in include.findtext('pose').split()]
        for include in world.findall('include')
    }
    assert includes['x500_uavcup_aruco'][:3] == [-1.0, 0.0, 0.006]
    assert includes['aruco_cargo_80mm'][:3] == [1.0, 0.0, 0.0]


def test_full_landing_launch_reuses_disabled_component_configs():
    launch_text = (
        PACKAGE_ROOT / 'launch/sim_aruco_landing.launch.py'
    ).read_text(encoding='utf-8')
    assert "executable='gz_camera_bridge'" in launch_text
    assert "executable='aruco_detector_node'" in launch_text
    assert "executable='aruco_landing_pid_node'" in launch_text
    assert "executable='cmd_vel_to_px4'" in launch_text

    workspace_src = PACKAGE_ROOT.parent
    landing_path = workspace_src / 'px4_uavcup_control/config/landing.yaml'
    bridge_path = (
        workspace_src / 'px4_uavcup_px4_bridge/config/px4_bridge.yaml')
    with landing_path.open(encoding='utf-8') as stream:
        landing = yaml.safe_load(stream)['aruco_landing_pid'][
            'ros__parameters']
    with bridge_path.open(encoding='utf-8') as stream:
        bridge = yaml.safe_load(stream)['cmd_vel_to_px4']['ros__parameters']
    assert landing['enabled'] is False
    assert bridge['hold_current_altitude_on_enable'] is True


def test_simulation_launches_override_real_target_size():
    for launch_name in ('sim_aruco_detector.launch.py',
                        'sim_aruco_landing.launch.py'):
        launch_text = (
            PACKAGE_ROOT / 'launch' / launch_name
        ).read_text(encoding='utf-8')
        assert "'marker_size_m': 0.25" in launch_text
        assert "'secondary_marker_id': 1" in launch_text
        assert "'secondary_marker_size_m': 0.08" in launch_text
    landing_launch = (
        PACKAGE_ROOT / 'launch/sim_aruco_landing.launch.py'
    ).read_text(encoding='utf-8')
    assert "'secondary_pose_topic': '/uav/aruco/secondary_pose'" in landing_launch
    assert "'secondary_switch_distance_m': 0.8" in landing_launch
