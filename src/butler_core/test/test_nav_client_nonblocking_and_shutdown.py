"""Priority 1 tests: non-blocking Nav2 server check and destruction-safe callbacks."""

import json
import threading
import time

from action_msgs.msg import GoalStatus
from butler_interfaces.action import DeliverOrder
from butler_interfaces.msg import OrderStatus
from butler_interfaces.srv import AddOrder
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from butler_core.butler_node import ButlerNode
from butler_core.confirmation_manager import ConfirmationManager
from butler_core.mock_nav_server import MockNavServer
from butler_core.navigation_client import NavigationClient
from butler_core.order_manager import OrderManager
from butler_core.state_machine import ButlerStateMachine
from test_phase6_cancel_watchdog import LOCATIONS_YAML, _FakeActionClient, _FakeNode


class _NoWaitActionClient(_FakeActionClient):
    """Fake ActionClient that fails loudly if blocking wait_for_server is ever called."""

    def __init__(self, node, action_type, action_name, callback_group=None):
        super().__init__(node, action_type, action_name, callback_group)
        self.ready = False

    def wait_for_server(self, timeout_sec=5.0):
        raise AssertionError(f'Blocking wait_for_server({timeout_sec}) must not be called.')


def test_navigation_server_unavailable_is_nonblocking_and_fails_cleanly(monkeypatch):
    monkeypatch.setattr('butler_core.navigation_client.ActionClient', _NoWaitActionClient)
    node = _FakeNode()
    nav = NavigationClient(node=node, locations_file=str(LOCATIONS_YAML))
    om = OrderManager(['table_1', 'table_2', 'table_3'])
    cm = ConfirmationManager(node)
    results = []
    sm = ButlerStateMachine(
        node=node,
        order_manager=om,
        confirmation_manager=cm,
        nav_client=nav,
        max_nav_retries=1,
        on_order_complete=lambda ok, st, summary: results.append((ok, st, summary)),
    )
    try:
        t0 = time.monotonic()
        ok, msg = sm.start_order(['table_1'])
        assert ok, msg
        deadline = time.monotonic() + 1.0
        while not results and time.monotonic() < deadline:
            time.sleep(0.01)
        elapsed = time.monotonic() - t0

        assert elapsed < 0.5
        assert len(results) == 1
        assert results[0][0] is False
        assert results[0][1] == OrderStatus.STATE_FAILED
        assert sm.state() == OrderStatus.STATE_IDLE
    finally:
        sm.shutdown()


def test_server_disappearing_during_order_execution_triggers_controlled_failure(monkeypatch):
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'use_sim_time:=false',
            '-p',
            'readiness_mode:=disabled',
            '-p',
            'confirm_mode:=auto',
        ],
        domain_id=94,
    )
    butler = ButlerNode()
    mock_nav = MockNavServer(arrival_delay_sec=0.15)
    client = Node('server_drop_test_client')
    deliver_cli = ActionClient(client, DeliverOrder, '/butler/deliver_order')

    tray_history = []
    qos = QoSProfile(
        depth=20,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    client.create_subscription(
        String,
        '/butler/tray_status',
        lambda m: tray_history.append(json.loads(m.data)),
        qos,
    )

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(butler)
    executor.add_node(mock_nav)
    executor.add_node(client)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    try:
        deadline = time.monotonic() + 8.0
        while not deliver_cli.server_is_ready() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert deliver_cli.server_is_ready()

        # First goal ('kitchen') runs normally; once table_1 leg begins, simulate Nav2 disappearing
        orig_server_ready = butler._nav_client._client.server_is_ready
        dropped = [False]

        def _server_ready_with_drop():
            if dropped[0]:
                return False
            return orig_server_ready()

        monkeypatch.setattr(
            butler._nav_client._client, 'server_is_ready', _server_ready_with_drop
        )

        goal = DeliverOrder.Goal(table_ids=['table_1'], confirm_timeout_sec=1.0)
        send_fut = deliver_cli.send_goal_async(goal)
        send_deadline = time.monotonic() + 5.0
        while not send_fut.done() and time.monotonic() < send_deadline:
            time.sleep(0.01)
        gh = send_fut.result()
        assert gh.accepted
        res_fut = gh.get_result_async()

        # Wait for kitchen pickup AND table_1 goal arrival at MockNavServer, then drop server
        drop_deadline = time.monotonic() + 5.0
        while time.monotonic() < drop_deadline:
            if (
                any(item.get('carrying_food') for item in tray_history)
                and len(mock_nav.get_received_poses()) >= 2
            ):
                break
            time.sleep(0.01)
        assert len(mock_nav.get_received_poses()) >= 2
        dropped[0] = True
        mock_nav.set_fail_count(1)
        retry_deadline = time.monotonic() + 3.0
        while not res_fut.done() and not any(
            'retrying' in item.get('detail', '') for item in tray_history
        ) and time.monotonic() < retry_deadline:
            time.sleep(0.01)
        executor.remove_node(mock_nav)
        mock_nav.destroy_node()
        t_wait0 = time.monotonic()
        res_deadline = time.monotonic() + 5.0
        while not res_fut.done() and time.monotonic() < res_deadline:
            time.sleep(0.01)
        assert res_fut.done(), 'Order stalled instead of failing via non-blocking path'
        assert (time.monotonic() - t_wait0) < 3.0

        wrapped = res_fut.result()
        assert wrapped.status == GoalStatus.STATUS_ABORTED
        assert wrapped.result.success is False
        assert wrapped.result.final_state == OrderStatus.STATE_FAILED
        assert wrapped.result.timed_out_tables == ['table_1']
        assert butler._state_machine.is_idle()
    finally:
        executor.shutdown()
        spin_th.join(timeout=2.0)
        client.destroy_node()
        butler.destroy_node()
        rclpy.shutdown()


def test_node_shutdown_during_navigation_callbacks_is_clean():
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'use_sim_time:=false',
            '-p',
            'readiness_mode:=disabled',
        ],
        domain_id=97,
    )
    butler = ButlerNode()
    mock_nav = MockNavServer(arrival_delay_sec=0.25)
    client = Node('shutdown_cb_test_client')
    add_cli = client.create_client(AddOrder, '/butler/add_order')

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(butler)
    executor.add_node(mock_nav)
    executor.add_node(client)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    try:
        assert add_cli.wait_for_service(timeout_sec=5.0)
        fut = add_cli.call_async(AddOrder.Request(table_id='table_1', order_id='cb_shutdown'))
        deadline = time.monotonic() + 5.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert fut.done() and fut.result().accepted

        # Wait until navigation goal is active in MockNavServer, then destroy butler mid-flight
        nav_deadline = time.monotonic() + 5.0
        while not mock_nav.get_received_poses() and time.monotonic() < nav_deadline:
            time.sleep(0.01)
        assert len(mock_nav.get_received_poses()) >= 1

        butler.destroy_node()
        # Late asynchronous callbacks invoked during/after shutdown must not raise
        butler._nav_client._on_watchdog_timer(1)
        butler._state_machine._on_nav_done(
            1, 'kitchen', False, GoalStatus.STATUS_ABORTED, 'late callback'
        )
        butler._state_machine._on_confirm_timeout('kitchen', 1)
    finally:
        executor.shutdown()
        spin_th.join(timeout=2.0)
        client.destroy_node()
        mock_nav.destroy_node()
        rclpy.shutdown()


def test_no_publisher_operations_after_node_destruction():
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'use_sim_time:=false',
            '-p',
            'readiness_mode:=disabled',
        ],
        domain_id=98,
    )
    butler = ButlerNode()
    destroyed = [False]
    post_destroy_calls = []

    orig_status_pub = butler._status_pub.publish
    orig_tray_pub = butler._tray_status_pub.publish

    def _spy_status(msg):
        if destroyed[0]:
            post_destroy_calls.append(('status', msg))
        return orig_status_pub(msg)

    def _spy_tray(msg):
        if destroyed[0]:
            post_destroy_calls.append(('tray', msg))
        return orig_tray_pub(msg)

    butler._status_pub.publish = _spy_status
    butler._tray_status_pub.publish = _spy_tray

    try:
        butler.destroy_node()
        destroyed[0] = True

        # Trigger every publish entry point after destruction
        butler._publish_periodic_status()
        butler._on_status_change(OrderStatus())
        butler._publish_status_and_feedback(OrderStatus())
        butler._on_readiness_changed(False, ['destroyed'])
        butler._on_order_complete(False, OrderStatus.STATE_FAILED, 'post-destroy')
        assert post_destroy_calls == []
    finally:
        rclpy.shutdown()


def test_high_rate_status_timer_and_state_transitions_have_no_deadlock():
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'use_sim_time:=false',
            '-p',
            'readiness_mode:=disabled',
            '-p',
            'confirm_mode:=table_only',
            '-p',
            'table_timeout_sec:=0.08',
            '-p',
            'status_publish_rate_hz:=100.0',
        ],
        domain_id=91,
    )
    butler = ButlerNode()
    mock_nav = MockNavServer(arrival_delay_sec=0.02)
    client = Node('deadlock_stress_client')
    deliver_cli = ActionClient(client, DeliverOrder, '/butler/deliver_order')

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(butler)
    executor.add_node(mock_nav)
    executor.add_node(client)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    try:
        ready_dl = time.monotonic() + 5.0
        while not deliver_cli.server_is_ready() and time.monotonic() < ready_dl:
            time.sleep(0.02)
        assert deliver_cli.server_is_ready()

        for _ in range(3):
            send_fut = deliver_cli.send_goal_async(
                DeliverOrder.Goal(table_ids=['table_1'], confirm_timeout_sec=0.08)
            )
            dl = time.monotonic() + 5.0
            while not send_fut.done() and time.monotonic() < dl:
                time.sleep(0.01)
            gh = send_fut.result()
            assert gh.accepted
            res_fut = gh.get_result_async()
            while not res_fut.done() and time.monotonic() < dl:
                time.sleep(0.01)
            assert res_fut.done()
            assert res_fut.result().result.final_state == OrderStatus.STATE_FAILED
            idle_dl = time.monotonic() + 3.0
            while not butler._state_machine.is_idle() and time.monotonic() < idle_dl:
                time.sleep(0.01)
            assert butler._state_machine.is_idle()
    finally:
        with mock_nav._lock:
            for ev in mock_nav._active_cancel_events.values():
                ev.set()
        executor.shutdown()
        spin_th.join(timeout=2.0)
        assert not spin_th.is_alive()
        client.destroy_node()
        mock_nav.destroy_node()
        butler.destroy_node()
        rclpy.shutdown()
