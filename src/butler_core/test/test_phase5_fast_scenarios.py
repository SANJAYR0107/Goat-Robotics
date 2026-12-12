"""Phase 5 fast integration tests (all 7 scenarios + edge cases in <1 min via mock Nav2)."""

import json
import os
import signal
import subprocess
import time

from butler_interfaces.action import DeliverOrder
from butler_interfaces.msg import OrderStatus
from butler_interfaces.srv import AddOrder, CancelTables, ConfirmStep
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from butler_core.butler_engine import ButlerEngine, NavigateAction


class _MockTestClient(Node):
    def __init__(self):
        super().__init__('phase5_mock_test_client')
        self.deliver_cli = ActionClient(self, DeliverOrder, '/butler/deliver_order')
        self.add_cli = self.create_client(AddOrder, '/butler/add_order')
        self.confirm_cli = self.create_client(ConfirmStep, '/butler/confirm')
        self.cancel_cli = self.create_client(CancelTables, '/butler/cancel')
        self.mock_param_cli = self.create_client(
            SetParameters, '/mock_nav_server/set_parameters'
        )
        self.latest_status = None
        self.latest_tray = None
        self.status_history = []
        self.create_subscription(OrderStatus, '/butler/status', self._on_status, 50)
        self.create_subscription(String, '/butler/tray_status', self._on_tray, 50)

    def _on_status(self, msg: OrderStatus):
        self.latest_status = msg
        entry = (msg.state, msg.current_target, tuple(msg.pending_tables))
        if not self.status_history or self.status_history[-1] != entry:
            self.status_history.append(entry)

    def _on_tray(self, msg: String):
        self.latest_tray = json.loads(msg.data)

    def spin_until(self, predicate, timeout_sec=10.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=0.01)
        return predicate()

    def confirm(self, location: str, accept: bool = True):
        req = ConfirmStep.Request()
        req.location = location
        req.accept = accept
        fut = self.confirm_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()

    def cancel(self, tables):
        req = CancelTables.Request()
        req.table_ids = list(tables)
        fut = self.cancel_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()

    def add_order(self, table_id: str, order_id: str = ''):
        req = AddOrder.Request()
        req.table_id = table_id
        req.order_id = order_id
        fut = self.add_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()

    def set_mock_fail_count(self, fail_count: int):
        req = SetParameters.Request()
        val = ParameterValue(
            type=ParameterType.PARAMETER_INTEGER, integer_value=int(fail_count)
        )
        req.parameters = [Parameter(name='fail_count', value=val)]
        fut = self.mock_param_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        assert fut.result().results[0].successful

    def send_deliver_goal(self, table_ids, confirm_timeout_sec=0.0):
        goal = DeliverOrder.Goal()
        goal.table_ids = list(table_ids)
        goal.confirm_timeout_sec = float(confirm_timeout_sec)
        send_fut = self.deliver_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=5.0)
        gh = send_fut.result()
        assert gh.accepted
        return gh, gh.get_result_async()


@pytest.fixture(scope='module')
def mock_stack():
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '88'
    log_file = open('/tmp/phase5_mock_launch.log', 'w', encoding='utf-8')
    proc = subprocess.Popen(
        [
            'ros2',
            'launch',
            'butler_bringup',
            'restaurant_butler.launch.py',
            'use_mock_nav:=true',
            'mock_delay_sec:=0.05',
            'kitchen_timeout_sec:=1.2',
            'table_timeout_sec:=1.2',
        ],
        stdout=log_file,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )

    rclpy.init(domain_id=88)
    client = _MockTestClient()
    try:
        ready = client.spin_until(
            lambda: (
                client.deliver_cli.server_is_ready()
                and client.add_cli.service_is_ready()
                and client.confirm_cli.service_is_ready()
                and client.cancel_cli.service_is_ready()
                and client.mock_param_cli.service_is_ready()
                and client.latest_status is not None
                and client.latest_status.state == OrderStatus.STATE_IDLE
                and client.latest_tray is not None
                and client.latest_tray.get('nav_ready') is True
            ),
            timeout_sec=20.0,
        )
        assert ready, 'Mock butler stack did not become ready within 20s'
        yield client
    finally:
        client.destroy_node()
        rclpy.shutdown()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(timeout=3.0)
                break
            except subprocess.TimeoutExpired:
                continue
        log_file.close()


def _wait_idle(c: _MockTestClient):
    assert c.spin_until(
        lambda: c.latest_status is not None and c.latest_status.state == OrderStatus.STATE_IDLE,
        timeout_sec=5.0,
    )


def test_all_7_scenarios_against_mock_under_one_minute(mock_stack: _MockTestClient):
    t_start = time.monotonic()
    c = mock_stack

    # Scenario 1: Single table delivery
    _wait_idle(c)
    _, res_fut = c.send_deliver_goal(['table_1'], 5.0)
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM)
    assert c.confirm('kitchen', True).accepted
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_TABLE_CONFIRM)
    assert c.confirm('table_1', True).accepted
    assert c.spin_until(res_fut.done)
    r1 = res_fut.result().result
    assert r1.success and r1.final_state == OrderStatus.STATE_COMPLETED
    assert list(r1.delivered_tables) == ['table_1']

    # Scenario 2: Kitchen confirmation timeout (1.2s default from launch)
    _wait_idle(c)
    c.status_history.clear()
    _, res_fut = c.send_deliver_goal(['table_1'])
    assert c.spin_until(res_fut.done, timeout_sec=5.0)
    r2 = res_fut.result().result
    assert not r2.success and r2.final_state == OrderStatus.STATE_FAILED
    assert all(st != OrderStatus.STATE_GOING_TO_TABLE for st, _, _ in c.status_history)

    # Scenario 3: Table timeout returns via kitchen before home
    _wait_idle(c)
    c.status_history.clear()
    _, res_fut = c.send_deliver_goal(['table_2'], 0.6)
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM)
    assert c.confirm('kitchen', True).accepted
    assert c.spin_until(res_fut.done, timeout_sec=5.0)
    r3 = res_fut.result().result
    assert not r3.success and r3.final_state == OrderStatus.STATE_FAILED
    assert list(r3.timed_out_tables) == ['table_2']
    assert any(st == OrderStatus.STATE_RETURNING_TO_KITCHEN for st, _, _ in c.status_history)

    # Scenario 4: Cancel before kitchen pickup -> direct home
    _wait_idle(c)
    c.status_history.clear()
    _, res_fut = c.send_deliver_goal(['table_1'], 5.0)
    assert c.cancel([]).accepted
    assert c.spin_until(res_fut.done, timeout_sec=5.0)
    r4 = res_fut.result().result
    assert not r4.success and r4.final_state == OrderStatus.STATE_CANCELLED
    assert all(st != OrderStatus.STATE_RETURNING_TO_KITCHEN for st, _, _ in c.status_history)

    # Scenario 5: Cancel after pickup -> kitchen then home
    _wait_idle(c)
    c.status_history.clear()
    _, res_fut = c.send_deliver_goal(['table_1'], 5.0)
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM)
    assert c.confirm('kitchen', True).accepted
    assert c.cancel([]).accepted
    assert c.spin_until(res_fut.done, timeout_sec=5.0)
    r5 = res_fut.result().result
    assert not r5.success and r5.final_state == OrderStatus.STATE_CANCELLED
    assert any(st == OrderStatus.STATE_RETURNING_TO_KITCHEN for st, _, _ in c.status_history)

    # Scenario 6: Multi-table delivery with shortest route (table_3, table_1, table_2 -> 1, 2, 3)
    _wait_idle(c)
    _, res_fut = c.send_deliver_goal(['table_3', 'table_1', 'table_2'], 5.0)
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM)
    assert c.confirm('kitchen', True).accepted
    visited = []
    for _ in range(3):
        assert c.spin_until(
            lambda: c.latest_status.state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        )
        tbl = c.latest_status.current_target
        visited.append(tbl)
        assert c.confirm(tbl, True).accepted
    assert visited == ['table_1', 'table_2', 'table_3']
    assert c.spin_until(res_fut.done, timeout_sec=5.0)
    r6 = res_fut.result().result
    assert r6.success and r6.final_state == OrderStatus.STATE_COMPLETED
    assert list(r6.delivered_tables) == ['table_1', 'table_2', 'table_3']

    # Scenario 7: Multi-table partial cancel (table_2) + timeout (table_3)
    _wait_idle(c)
    _, res_fut = c.send_deliver_goal(['table_1', 'table_2', 'table_3'], 0.7)
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM)
    assert c.confirm('kitchen', True).accepted
    assert c.cancel(['table_2']).accepted
    assert c.spin_until(
        lambda: c.latest_status.state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and c.latest_status.current_target == 'table_1'
    )
    assert c.confirm('table_1', True).accepted
    assert c.spin_until(res_fut.done, timeout_sec=5.0)
    r7 = res_fut.result().result
    assert r7.success and r7.final_state == OrderStatus.STATE_COMPLETED
    assert list(r7.delivered_tables) == ['table_1']
    assert list(r7.cancelled_tables) == ['table_2']
    assert list(r7.timed_out_tables) == ['table_3']

    elapsed = time.monotonic() - t_start
    assert elapsed < 30.0, f'All 7 mock scenarios took too long: {elapsed:.2f}s'


def test_mock_edge_cases_midtrip_batch_duplicates_cancel_after_delivery_and_nav_fail(
    mock_stack: _MockTestClient,
):
    c = mock_stack
    _wait_idle(c)

    # 1) Start via AddOrder, add pre-pickup batch member, reject duplicates & invalid table
    r_inv = c.add_order('table_99', '')
    assert not r_inv.accepted

    r_o1 = c.add_order('table_1', 'dup_id')
    assert r_o1.accepted and r_o1.order_id == 'dup_id'
    r_o3 = c.add_order('table_3', 'batch_t3')
    assert r_o3.accepted and r_o3.order_id == 'batch_t3'
    assert not c.add_order('table_1', '').accepted
    assert not c.add_order('table_2', 'dup_id').accepted

    # Wait at kitchen and accept pickup; afterwards add_order for table_2 queues for next trip
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM)
    assert c.confirm('kitchen', True).accepted

    r_q = c.add_order('table_2', 'queued_t2')
    assert r_q.accepted
    assert c.spin_until(
        lambda: c.latest_tray is not None and c.latest_tray['queued_tables'] == ['table_2']
    )

    # Arrive at table_1, confirm delivery, then cancel-after-delivery must be rejected
    assert c.spin_until(
        lambda: c.latest_status.state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and c.latest_status.current_target == 'table_1'
    )
    assert c.confirm('table_1', True).accepted
    c_after = c.cancel(['table_1'])
    assert not c_after.accepted and 'delivered' in c_after.message.lower()

    # Complete batched table_3 on current trip
    assert c.spin_until(
        lambda: c.latest_status.state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and c.latest_status.current_target == 'table_3'
    )
    assert c.confirm('table_3', True).accepted

    # Queued batch for table_2 auto-starts after current trip returns home
    assert c.spin_until(
        lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM
        and c.latest_status.ordered_tables == ['table_2'],
        timeout_sec=5.0,
    )
    assert c.confirm('kitchen', True).accepted
    assert c.spin_until(
        lambda: c.latest_status.state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and c.latest_status.current_target == 'table_2',
        timeout_sec=5.0,
    )
    assert c.confirm('table_2', True).accepted
    _wait_idle(c)

    # 2) Mock Nav2 single failure recovers via retry; double failure at kitchen falls back home
    c.set_mock_fail_count(1)
    _, res_retry = c.send_deliver_goal(['table_1'], 5.0)
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM)
    assert c.confirm('kitchen', True).accepted
    assert c.spin_until(lambda: c.latest_status.state == OrderStatus.STATE_WAITING_TABLE_CONFIRM)
    assert c.confirm('table_1', True).accepted
    assert c.spin_until(res_retry.done, timeout_sec=5.0)
    assert res_retry.result().result.success is True

    _wait_idle(c)
    c.set_mock_fail_count(2)
    _, res_fail = c.send_deliver_goal(['table_1'], 5.0)
    assert c.spin_until(res_fail.done, timeout_sec=5.0)
    rf = res_fail.result().result
    assert not rf.success and rf.final_state == OrderStatus.STATE_FAILED
    c.set_mock_fail_count(0)


def test_engine_edge_case_cancel_last_table_before_pickup():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    _, _, actions = eng.start_order(['table_1', 'table_2'])
    assert _last_nav_loc(actions) == 'kitchen'
    ok1, c1, _, a1 = eng.on_cancel(['table_1'])
    assert ok1 and c1 == ['table_1'] and a1 == []
    ok2, c2, _, a2 = eng.on_cancel(['table_2'])
    assert ok2 and c2 == ['table_2']
    assert _last_nav_loc(a2) == 'home'
    assert eng.tray() == frozenset()


def _last_nav_loc(actions):
    navs = [a for a in actions if isinstance(a, NavigateAction)]
    return navs[-1].location if navs else None
