"""Tests for full simulation + Nav2 startup readiness gating and GUI preflight hardening."""

import json
from pathlib import Path
import threading
import time

from builtin_interfaces.msg import Time
from butler_interfaces.action import DeliverOrder
from butler_interfaces.msg import OrderStatus
from butler_interfaces.srv import AddOrder
from gazebo_msgs.srv import GetModelList
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as ClockMsg
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from butler_core.butler_node import ButlerNode
from butler_core.mock_nav_server import MockNavServer
from butler_core.readiness_checker import DEFAULT_LIFECYCLE_NODES
from butler_tools import order_cli


class _SimEnvStub(Node):
    """Publishes mock Gazebo /clock, /odom, /get_model_list, TF, and Nav2 lifecycle states."""

    def __init__(self):
        super().__init__('gazebo')
        self.spawned = False
        self.bt_active = False

        self.clock_pub = self.create_publisher(ClockMsg, '/clock', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_pub = TransformBroadcaster(self)
        self.static_tf_pub = StaticTransformBroadcaster(self)

        self.create_service(GetModelList, '/get_model_list', self._on_models)
        for lc_name in DEFAULT_LIFECYCLE_NODES:
            self.create_service(
                GetState,
                f'/{lc_name}/get_state',
                lambda req, resp, n=lc_name: self._on_lc_state(n, resp),
            )

    def _on_models(self, req, resp):
        del req
        resp.success = True
        resp.model_names = ['ground_plane', 'butler_robot'] if self.spawned else ['ground_plane']
        return resp

    def _on_lc_state(self, name: str, resp):
        active = True if name != 'bt_navigator' else self.bt_active
        resp.current_state = State(
            id=State.PRIMARY_STATE_ACTIVE if active else State.PRIMARY_STATE_INACTIVE,
            label='active' if active else 'inactive',
        )
        return resp

    def publish_pulse(self, publish_odom_tf=True, publish_map_tf=True, sec=2):
        stamp = Time(sec=sec, nanosec=0)
        self.clock_pub.publish(ClockMsg(clock=stamp))
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        self.odom_pub.publish(odom)

        t_laser = TransformStamped()
        t_laser.header.stamp = stamp
        t_laser.header.frame_id = 'base_footprint'
        t_laser.child_frame_id = 'laser_link'
        t_laser.transform.rotation.w = 1.0
        self.static_tf_pub.sendTransform(t_laser)

        tfs = []
        if publish_odom_tf:
            t_odom = TransformStamped()
            t_odom.header.stamp = stamp
            t_odom.header.frame_id = 'odom'
            t_odom.child_frame_id = 'base_footprint'
            t_odom.transform.rotation.w = 1.0
            tfs.append(t_odom)
        if publish_map_tf:
            t_map = TransformStamped()
            t_map.header.stamp = stamp
            t_map.header.frame_id = 'map'
            t_map.child_frame_id = 'odom'
            t_map.transform.rotation.w = 1.0
            tfs.append(t_map)
        if tfs:
            self.tf_pub.sendTransform(tfs)


def test_readiness_gate_rejects_until_gazebo_spawn_odom_tf_and_lifecycle_ready():
    rclpy.init(
        args=['--ros-args', '-p', 'use_sim_time:=true'],
        domain_id=93,
    )
    butler = ButlerNode()
    mock_nav = MockNavServer(arrival_delay_sec=0.05)
    sim_stub = _SimEnvStub()
    client = Node('readiness_test_client')

    tray_payload = [None]
    qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    client.create_subscription(
        String,
        '/butler/tray_status',
        lambda m: tray_payload.__setitem__(0, json.loads(m.data)),
        qos,
    )
    deliver_cli = ActionClient(client, DeliverOrder, '/butler/deliver_order')
    add_cli = client.create_client(AddOrder, '/butler/add_order')

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(butler)
    executor.add_node(mock_nav)
    executor.add_node(sim_stub)
    executor.add_node(client)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    def spin_until(pred, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if pred():
                return True
            time.sleep(0.03)
        return pred()

    try:
        assert spin_until(
            lambda: deliver_cli.server_is_ready()
            and add_cli.service_is_ready()
            and tray_payload[0] is not None
        )

        # 1) Startup incomplete (no spawn, no clock/odom, no TF, bt_navigator inactive)
        assert tray_payload[0]['nav_ready'] is False
        reasons = ' | '.join(tray_payload[0]['nav_not_ready_reasons'])
        assert 'butler_robot' in reasons or '/get_model_list' in reasons
        assert '/clock' in reasons
        assert '/odom' in reasons
        assert 'bt_navigator' in reasons
        assert 'TF' in reasons

        # Goal MUST be rejected instead of silently accepting and immediately failing
        g1 = DeliverOrder.Goal(table_ids=['table_1'], confirm_timeout_sec=5.0)
        f1 = deliver_cli.send_goal_async(g1)
        assert spin_until(f1.done)
        assert not f1.result().accepted

        a1 = add_cli.call_async(AddOrder.Request(table_id='table_1', order_id='early_ord'))
        assert spin_until(a1.done)
        assert a1.result().accepted is False
        assert 'not ready' in a1.result().message.lower()

        # 2) Publish clock, odom, TF (WITHOUT spawn or active bt_navigator) -> STILL rejects
        sim_stub.publish_pulse(publish_odom_tf=False, publish_map_tf=False, sec=2)
        time.sleep(0.7)
        ready_partial, partial_reasons = butler._readiness.check_ready()
        assert not ready_partial
        assert any('odom' in r for r in partial_reasons)

        # 3) Enable spawn, TF, and bt_navigator active + pulse clock/odom -> READY
        sim_stub.spawned = True
        sim_stub.bt_active = True
        for s in range(3, 8):
            sim_stub.publish_pulse(publish_odom_tf=True, publish_map_tf=True, sec=s)
            time.sleep(0.15)
            if butler._readiness.check_ready()[0]:
                break

        assert spin_until(
            lambda: tray_payload[0] is not None and tray_payload[0].get('nav_ready') is True,
            timeout=5.0,
        )

        # 4) Retry same goal -> now ACCEPTED and completes cleanly in auto mode!
        butler._state_machine.update_runtime_config(confirm_mode='auto')
        g2 = DeliverOrder.Goal(table_ids=['table_1'], confirm_timeout_sec=5.0)
        f2 = deliver_cli.send_goal_async(g2)
        assert spin_until(f2.done)
        gh2 = f2.result()
        assert gh2.accepted
        r2_fut = gh2.get_result_async()
        assert spin_until(r2_fut.done, timeout=8.0)
        r2 = r2_fut.result().result
        assert r2.success is True
        assert list(r2.delivered_tables) == ['table_1']
    finally:
        with mock_nav._lock:
            for ev in mock_nav._active_cancel_events.values():
                ev.set()
        executor.shutdown()
        spin_th.join(timeout=2.0)
        client.destroy_node()
        sim_stub.destroy_node()
        mock_nav.destroy_node()
        butler.destroy_node()
        rclpy.shutdown()


def test_launch_files_include_gui_mitshm_and_software_gl_hardening():
    ws_src = Path(__file__).resolve().parents[2]
    sim_txt = (ws_src / 'butler_gazebo' / 'launch' / 'sim.launch.py').read_text(
        encoding='utf-8'
    )
    nav_txt = (ws_src / 'butler_navigation' / 'launch' / 'navigation.launch.py').read_text(
        encoding='utf-8'
    )
    bringup_txt = (
        ws_src / 'butler_bringup' / 'launch' / 'restaurant_butler.launch.py'
    ).read_text(encoding='utf-8')

    assert 'QT_X11_NO_MITSHM' in sim_txt
    assert 'software_gl' in sim_txt
    assert '_check_gui_display' in sim_txt
    assert 'software_gl' in nav_txt and 'QT_X11_NO_MITSHM' in nav_txt
    assert 'software_gl' in bringup_txt and 'readiness_mode' in bringup_txt


def test_immediate_submit_after_idle_and_wait_ready_race(monkeypatch, capsys):
    rclpy.init(
        args=['--ros-args', '-p', 'use_sim_time:=true'],
        domain_id=97,
    )
    butler = ButlerNode()
    mock_nav = MockNavServer(arrival_delay_sec=0.05)
    sim_stub = _SimEnvStub()
    client = Node('readiness_race_probe')

    status_latest = [None]
    tray_latest = [None]
    qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    client.create_subscription(
        OrderStatus,
        '/butler/status',
        lambda m: status_latest.__setitem__(0, m),
        qos,
    )
    client.create_subscription(
        String,
        '/butler/tray_status',
        lambda m: tray_latest.__setitem__(0, json.loads(m.data)),
        qos,
    )

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(butler)
    executor.add_node(mock_nav)
    executor.add_node(sim_stub)
    executor.add_node(client)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    orig_shutdown = rclpy.shutdown
    monkeypatch.setattr(order_cli.rclpy, 'init', lambda *a, **kw: None)
    monkeypatch.setattr(order_cli.rclpy, 'shutdown', lambda *a, **kw: None)

    try:
        # 1) Observe IDLE BEFORE Nav2 / Gazebo readiness
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            if status_latest[0] is not None and tray_latest[0] is not None:
                break
            time.sleep(0.02)
        assert status_latest[0] is not None
        assert status_latest[0].state == OrderStatus.STATE_IDLE
        assert tray_latest[0]['nav_ready'] is False

        # 2) Direct state-machine start_order AND CLI immediate submit both reject cleanly
        ok_direct, msg_direct = butler._state_machine.start_order(['table_1'], 1.0)
        assert ok_direct is False
        assert 'not ready' in msg_direct.lower()

        with pytest.raises(SystemExit) as exc_imm:
            order_cli.main(['--scenario', '1'])
        assert exc_imm.value.code == 2
        assert 'not ready' in capsys.readouterr().err.lower()
        assert len(mock_nav.get_received_poses()) == 0

        # 3) --wait-ready holds while unready, then succeeds cleanly when Nav2 becomes ready
        wait_outcome = {}

        def _run_wait_cli():
            try:
                order_cli.main(['--scenario', '1', '--wait-ready', '6.0'])
                wait_outcome['ok'] = True
            except BaseException as exc:  # noqa: BLE001
                wait_outcome['exc'] = exc

        cli_th = threading.Thread(target=_run_wait_cli, daemon=True)
        cli_th.start()
        time.sleep(0.6)
        assert cli_th.is_alive()
        assert len(mock_nav.get_received_poses()) == 0

        sim_stub.spawned = True
        sim_stub.bt_active = True
        for sec in range(2, 12):
            sim_stub.publish_pulse(publish_odom_tf=True, publish_map_tf=True, sec=sec)
            if not cli_th.is_alive():
                break
            time.sleep(0.2)
        cli_th.join(timeout=8.0)

        assert not cli_th.is_alive()
        assert wait_outcome.get('ok') is True, f'wait CLI outcome={wait_outcome}'
        out = capsys.readouterr().out
        assert "delivered=['table_1']" in out
        assert len(mock_nav.get_received_poses()) == 3
    finally:
        with mock_nav._lock:
            for ev in mock_nav._active_cancel_events.values():
                ev.set()
        executor.shutdown()
        spin_th.join(timeout=2.0)
        client.destroy_node()
        sim_stub.destroy_node()
        mock_nav.destroy_node()
        butler.destroy_node()
        orig_shutdown()
