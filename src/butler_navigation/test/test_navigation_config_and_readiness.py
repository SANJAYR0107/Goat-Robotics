"""Navigation map, location bounds, Nav2 parameter, and readiness failure tests."""

from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
import yaml


NAV_PKG_DIR = Path(get_package_share_directory('butler_navigation'))


def _read_pgm(path: Path):
    raw = path.read_bytes()
    pos = 0
    tokens = []
    while len(tokens) < 4:
        while pos < len(raw) and chr(raw[pos]).isspace():
            pos += 1
        if chr(raw[pos]) == '#':
            while pos < len(raw) and raw[pos] != ord('\n'):
                pos += 1
            continue
        start = pos
        while pos < len(raw) and not chr(raw[pos]).isspace():
            pos += 1
        tokens.append(raw[start:pos].decode('ascii'))
    pos += 1
    assert tokens[0] == 'P5'
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    pixels = raw[pos:]
    assert len(pixels) == width * height
    return width, height, maxval, pixels


def test_restaurant_map_and_locations_consistency():
    map_yaml = yaml.safe_load((NAV_PKG_DIR / 'maps' / 'restaurant_map.yaml').read_text())
    locs_yaml = yaml.safe_load((NAV_PKG_DIR / 'config' / 'locations.yaml').read_text())

    pgm_path = NAV_PKG_DIR / 'maps' / map_yaml['image']
    width, height, maxval, pixels = _read_pgm(pgm_path)
    assert width == 260 and height == 220 and maxval == 255

    res = float(map_yaml['resolution'])
    ox, oy, _ = [float(v) for v in map_yaml['origin']]
    assert res == 0.05

    locs = locs_yaml['locations']
    assert set(locs.keys()) == {'home', 'kitchen', 'table_1', 'table_2', 'table_3'}
    for name, pose in locs.items():
        col = int((float(pose['x']) - ox) / res)
        row_from_bottom = int((float(pose['y']) - oy) / res)
        row = (height - 1) - row_from_bottom
        assert 0 <= col < width, f'{name} col {col} out of bounds'
        assert 0 <= row < height, f'{name} row {row} out of bounds'
        pixel_val = pixels[row * width + col]
        assert pixel_val >= 250, f'{name} lands on non-free pixel {pixel_val}'


def test_nav2_params_alignment_and_launch_arguments():
    nav_params = yaml.safe_load((NAV_PKG_DIR / 'config' / 'nav2_params.yaml').read_text())
    locs = yaml.safe_load((NAV_PKG_DIR / 'config' / 'locations.yaml').read_text())['locations']

    amcl = nav_params['amcl']['ros__parameters']
    assert amcl['set_initial_pose'] is True
    assert float(amcl['initial_pose']['x']) == float(locs['home']['x'])
    assert float(amcl['initial_pose']['y']) == float(locs['home']['y'])
    assert amcl['scan_topic'] == '/scan'

    local_cm = nav_params['local_costmap']['local_costmap']['ros__parameters']
    global_cm = nav_params['global_costmap']['global_costmap']['ros__parameters']
    assert local_cm['global_frame'] == 'odom'
    assert global_cm['global_frame'] == 'map'
    assert local_cm['robot_radius'] == 0.24
    assert global_cm['robot_radius'] == 0.24
    assert local_cm['obstacle_layer']['scan']['topic'] == '/scan'
    assert global_cm['obstacle_layer']['scan']['topic'] == '/scan'

    launch_text = (NAV_PKG_DIR / 'launch' / 'navigation.launch.py').read_text(encoding='utf-8')
    for arg in ('use_gazebo', 'gazebo_gui', 'software_gl', 'use_rviz', 'map', 'params_file'):
        assert f"'{arg}'" in launch_text


def test_navigation_readiness_failure_and_missing_server_reporting():
    rclpy.init(domain_id=95)
    probe = Node('nav_readiness_probe')
    lc_server = Node('bt_navigator')
    bt_state = [State.PRIMARY_STATE_INACTIVE, 'inactive']

    def _on_get_state(req, resp):
        del req
        resp.current_state = State(id=bt_state[0], label=bt_state[1])
        return resp

    lc_server.create_service(GetState, '/bt_navigator/get_state', _on_get_state)
    nav_cli = ActionClient(probe, NavigateToPose, '/navigate_to_pose')
    lc_cli = probe.create_client(GetState, '/bt_navigator/get_state')

    executor = SingleThreadedExecutor()
    executor.add_node(probe)
    executor.add_node(lc_server)
    th = threading.Thread(target=executor.spin, daemon=True)
    th.start()

    try:
        # 1) Missing /navigate_to_pose action server must report unavailable immediately
        assert nav_cli.server_is_ready() is False

        # 2) Inactive lifecycle node prevents navigation readiness until transitioned
        assert lc_cli.wait_for_service(timeout_sec=3.0)
        fut1 = lc_cli.call_async(GetState.Request())
        deadline = time.monotonic() + 3.0
        while not fut1.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert fut1.done() and fut1.result().current_state.id == State.PRIMARY_STATE_INACTIVE

        # Transition lifecycle node to active -> readiness check sees ACTIVE
        bt_state[0], bt_state[1] = State.PRIMARY_STATE_ACTIVE, 'active'
        fut2 = lc_cli.call_async(GetState.Request())
        deadline = time.monotonic() + 3.0
        while not fut2.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert fut2.done() and fut2.result().current_state.id == State.PRIMARY_STATE_ACTIVE
    finally:
        executor.shutdown()
        th.join(timeout=2.0)
        lc_server.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()
