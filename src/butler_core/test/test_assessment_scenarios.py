"""Separate ROS 2 integration tests for all 7 assessment scenarios (plus 2a/2b, 3a/3b, 4a/4b)."""

import json
import math
from pathlib import Path
import threading
import time

from action_msgs.msg import GoalStatus
from butler_interfaces.action import DeliverOrder
from butler_interfaces.msg import OrderStatus
from butler_interfaces.srv import CancelTables, ConfirmStep
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import yaml

from butler_core.butler_node import ButlerNode
from butler_core.mock_nav_server import MockNavServer
from butler_tools import order_cli

LOCATIONS_YAML = (
    Path(__file__).resolve().parents[2]
    / 'butler_navigation'
    / 'config'
    / 'locations.yaml'
)


def _load_coords():
    data = yaml.safe_load(LOCATIONS_YAML.read_text(encoding='utf-8'))
    return {
        name: (float(vals['x']), float(vals['y']))
        for name, vals in data['locations'].items()
    }


LOCATION_COORDS = _load_coords()


def _pose_to_name(xy):
    x, y = xy
    for name, (lx, ly) in LOCATION_COORDS.items():
        if math.hypot(x - lx, y - ly) < 0.05:
            return name
    return f'({x:.2f},{y:.2f})'


class _AssessmentHarness:
    def __init__(self, domain_id=92):
        self.domain_id = domain_id
        rclpy.init(domain_id=domain_id)
        self.mock_nav = MockNavServer(arrival_delay_sec=0.06)
        self.butler = ButlerNode()
        self.client = Node('assessment_test_client')

        qos = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.lock = threading.Lock()
        self.latest_status = None
        self.status_history = []
        self.tray_history = []

        self.client.create_subscription(OrderStatus, '/butler/status', self._on_status, qos)
        self.client.create_subscription(String, '/butler/tray_status', self._on_tray, qos)

        self.deliver_cli = ActionClient(self.client, DeliverOrder, '/butler/deliver_order')
        self.confirm_cli = self.client.create_client(ConfirmStep, '/butler/confirm')
        self.cancel_cli = self.client.create_client(CancelTables, '/butler/cancel')
        self.param_cli = self.client.create_client(
            SetParameters, '/butler_node/set_parameters'
        )
        self.mock_param_cli = self.client.create_client(
            SetParameters, '/mock_nav_server/set_parameters'
        )

        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.mock_nav)
        self.executor.add_node(self.butler)
        self.executor.add_node(self.client)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()

        assert self.wait_until(
            lambda: (
                self.deliver_cli.server_is_ready()
                and self.confirm_cli.service_is_ready()
                and self.cancel_cli.service_is_ready()
                and self.param_cli.service_is_ready()
                and self.latest_status is not None
                and self.latest_status.state == OrderStatus.STATE_IDLE
            ),
            timeout_sec=10.0,
        )

    def _on_status(self, msg: OrderStatus):
        with self.lock:
            self.latest_status = msg
            self.status_history.append(
                (msg.state_name, msg.current_target, bool(msg.carrying_food))
            )

    def _on_tray(self, msg: String):
        data = json.loads(msg.data)
        snap = (
            data['state_name'],
            data['current_target'],
            tuple(data['tray']),
            bool(data['carrying_food']),
        )
        with self.lock:
            if not self.tray_history or self.tray_history[-1] != snap:
                self.tray_history.append(snap)

    def reset_capture(self):
        self.mock_nav.clear_received_poses()
        with self.lock:
            self.status_history.clear()
            self.tray_history.clear()

    def nav_sequence(self):
        return [_pose_to_name(p) for p in self.mock_nav.get_received_poses()]

    def wait_until(self, pred, timeout_sec=8.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if pred():
                return True
            time.sleep(0.015)
        return pred()

    def set_butler_config(
        self,
        confirm_mode='manual',
        kitchen_timeout_sec=0.5,
        table_timeout_sec=0.5,
        table_order_policy='shortest',
    ):
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='confirm_mode',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING, string_value=confirm_mode
                ),
            ),
            Parameter(
                name='kitchen_timeout_sec',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(kitchen_timeout_sec),
                ),
            ),
            Parameter(
                name='table_timeout_sec',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(table_timeout_sec),
                ),
            ),
            Parameter(
                name='table_order_policy',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING, string_value=table_order_policy
                ),
            ),
        ]
        fut = self.param_cli.call_async(req)
        assert self.wait_until(fut.done, timeout_sec=5.0)
        assert all(r.successful for r in fut.result().results)

    def set_mock_delay(self, delay_sec: float):
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='arrival_delay_sec',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE, double_value=float(delay_sec)
                ),
            )
        ]
        fut = self.mock_param_cli.call_async(req)
        assert self.wait_until(fut.done, timeout_sec=5.0)
        assert all(r.successful for r in fut.result().results)

    def send_order(self, tables, timeout=0.0):
        goal = DeliverOrder.Goal(table_ids=list(tables), confirm_timeout_sec=float(timeout))
        fut = self.deliver_cli.send_goal_async(goal)
        assert self.wait_until(fut.done, timeout_sec=5.0)
        gh = fut.result()
        assert gh.accepted
        return gh, gh.get_result_async()

    def confirm(self, location: str, accept: bool = True):
        req = ConfirmStep.Request(location=location, accept=accept)
        fut = self.confirm_cli.call_async(req)
        assert self.wait_until(fut.done, timeout_sec=5.0)
        return fut.result()

    def cancel(self, tables):
        req = CancelTables.Request(table_ids=list(tables))
        fut = self.cancel_cli.call_async(req)
        assert self.wait_until(fut.done, timeout_sec=5.0)
        return fut.result()

    def tray_snapshots(self):
        with self.lock:
            return list(self.tray_history)

    def current_status(self):
        with self.lock:
            return self.latest_status

    def wait_idle(self):
        assert self.wait_until(
            lambda: (
                self.current_status() is not None
                and self.current_status().state == OrderStatus.STATE_IDLE
            ),
            timeout_sec=5.0,
        )

    def close(self):
        with self.mock_nav._lock:
            for ev in self.mock_nav._active_cancel_events.values():
                ev.set()
        self.executor.shutdown()
        self.spin_thread.join(timeout=2.0)
        self.client.destroy_node()
        self.butler.destroy_node()
        self.mock_nav.destroy_node()
        rclpy.shutdown()


@pytest.fixture(scope='module')
def harness():
    h = _AssessmentHarness(domain_id=92)
    try:
        yield h
    finally:
        h.close()


def test_scenario_1_automatic_delivery(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.06)
    harness.set_butler_config(confirm_mode='auto')
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1'])
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_SUCCEEDED
    assert res.success is True
    assert res.final_state == OrderStatus.STATE_COMPLETED
    assert list(res.delivered_tables) == ['table_1']
    assert list(res.cancelled_tables) == []
    assert list(res.timed_out_tables) == []

    # Verify exact physical navigation sequence and no WAITING_* states
    assert harness.nav_sequence() == ['kitchen', 'table_1', 'home']
    assert harness.nav_sequence()[-1] == 'home'
    trays = harness.tray_snapshots()
    assert ('GOING_TO_TABLE', 'table_1', ('table_1',), True) in trays
    assert any(st == 'RETURNING_HOME' and tr == () and not cf for st, _, tr, cf in trays)
    assert all('WAITING_' not in st for st, _, _, _ in trays)


def test_scenario_2_kitchen_timeout(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.05)
    harness.set_butler_config(
        confirm_mode='manual', kitchen_timeout_sec=0.35, table_timeout_sec=0.35
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1'])
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM
    )
    # Nobody confirms at kitchen -> timeout -> direct home
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_ABORTED
    assert res.success is False
    assert res.final_state == OrderStatus.STATE_FAILED
    assert list(res.delivered_tables) == []
    assert list(res.cancelled_tables) == []
    assert list(res.timed_out_tables) == []
    assert harness.nav_sequence() == ['kitchen', 'home']
    assert harness.nav_sequence()[-1] == 'home'
    assert all(tr == () for _, _, tr, _ in harness.tray_snapshots())


def test_scenario_2_table_timeout(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.05)
    harness.set_butler_config(
        confirm_mode='table_only', kitchen_timeout_sec=0.35, table_timeout_sec=0.35
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1'])
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_1'
    )
    # Nobody confirms at table_1 -> timeout -> return safely via kitchen to home
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_ABORTED
    assert res.success is False
    assert res.final_state == OrderStatus.STATE_FAILED
    assert list(res.delivered_tables) == []
    assert list(res.cancelled_tables) == []
    assert list(res.timed_out_tables) == ['table_1']
    assert harness.nav_sequence() == ['kitchen', 'table_1', 'kitchen', 'home']
    assert harness.nav_sequence()[-1] == 'home'
    trays = harness.tray_snapshots()
    assert ('RETURNING_TO_KITCHEN', 'kitchen', ('table_1',), True) in trays
    assert any(st == 'RETURNING_HOME' and tr == () and not cf for st, _, tr, cf in trays)


def test_scenario_3a_kitchen_timeout(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.05)
    harness.set_butler_config(
        confirm_mode='kitchen_only', kitchen_timeout_sec=0.35, table_timeout_sec=0.35
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_2'])
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM
    )
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_ABORTED
    assert res.success is False
    assert res.final_state == OrderStatus.STATE_FAILED
    assert list(res.delivered_tables) == []
    assert list(res.cancelled_tables) == []
    assert list(res.timed_out_tables) == []
    assert harness.nav_sequence() == ['kitchen', 'home']
    assert 'table_2' not in harness.nav_sequence()


def test_scenario_3b_table_timeout(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.05)
    harness.set_butler_config(
        confirm_mode='manual', kitchen_timeout_sec=2.0, table_timeout_sec=0.35
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_2'])
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM
    )
    conf_k = harness.confirm('kitchen', True)
    assert conf_k.accepted

    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_2'
    )
    # No customer confirmation arrives at table_2 -> timeout -> kitchen first -> home
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_ABORTED
    assert res.success is False
    assert res.final_state == OrderStatus.STATE_FAILED
    assert list(res.delivered_tables) == []
    assert list(res.cancelled_tables) == []
    assert list(res.timed_out_tables) == ['table_2']
    assert harness.nav_sequence() == ['kitchen', 'table_2', 'kitchen', 'home']
    assert ('RETURNING_TO_KITCHEN', 'kitchen', ('table_2',), True) in harness.tray_snapshots()


def test_scenario_4a_cancel_going_to_table(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.6)
    harness.set_butler_config(
        confirm_mode='manual', kitchen_timeout_sec=3.0, table_timeout_sec=3.0
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1'])
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM
    )
    assert harness.confirm('kitchen', True).accepted
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_GOING_TO_TABLE
        and harness.current_status().current_target == 'table_1'
    )

    cancel_res = harness.cancel([])
    assert cancel_res.accepted and list(cancel_res.cancelled_tables) == ['table_1']
    # Cancel finishes old goal before replacement ('kitchen') is dispatched
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    res = res_fut.result().result
    assert res.success is False
    assert res.final_state == OrderStatus.STATE_CANCELLED
    assert list(res.delivered_tables) == []
    assert list(res.cancelled_tables) == ['table_1']
    assert list(res.timed_out_tables) == []
    assert harness.nav_sequence() == ['kitchen', 'table_1', 'kitchen', 'home']
    assert ('RETURNING_TO_KITCHEN', 'kitchen', ('table_1',), True) in harness.tray_snapshots()


def test_scenario_4b_cancel_going_to_kitchen(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.6)
    harness.set_butler_config(
        confirm_mode='manual', kitchen_timeout_sec=3.0, table_timeout_sec=3.0
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1'])
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_GOING_TO_KITCHEN
    )
    # Cancel while moving toward kitchen -> directly home, zero kitchen return
    cancel_res = harness.cancel([])
    assert cancel_res.accepted and list(cancel_res.cancelled_tables) == ['table_1']
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    res = res_fut.result().result
    assert res.success is False
    assert res.final_state == OrderStatus.STATE_CANCELLED
    assert list(res.delivered_tables) == []
    assert list(res.cancelled_tables) == ['table_1']
    assert list(res.timed_out_tables) == []
    assert harness.nav_sequence() == ['kitchen', 'home']
    assert all(st != 'RETURNING_TO_KITCHEN' for st, _, _, _ in harness.tray_snapshots())


def test_scenario_5_multiple_successful_deliveries(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.05)
    harness.set_butler_config(confirm_mode='auto', table_order_policy='shortest')
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1', 'table_2', 'table_3'])
    assert harness.wait_until(res_fut.done, timeout_sec=8.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_SUCCEEDED
    assert res.success is True
    assert res.final_state == OrderStatus.STATE_COMPLETED
    assert list(res.delivered_tables) == ['table_1', 'table_2', 'table_3']
    assert list(res.cancelled_tables) == []
    assert list(res.timed_out_tables) == []
    assert harness.nav_sequence() == ['kitchen', 'table_1', 'table_2', 'table_3', 'home']
    assert all(st != 'RETURNING_TO_KITCHEN' for st, _, _, _ in harness.tray_snapshots())


def test_scenario_6_table_timeout_in_multiple_orders(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.05)
    harness.set_butler_config(
        confirm_mode='table_only', kitchen_timeout_sec=1.0, table_timeout_sec=0.35
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1', 'table_2', 'table_3'])
    # Arrive at table_1 and wait -> DO NOT confirm so table_1 times out
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_1'
    )
    # Wait for table_2 arrival after table_1 timeout, then confirm table_2 & table_3
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_2',
        timeout_sec=5.0,
    )
    assert harness.confirm('table_2', True).accepted
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_3',
        timeout_sec=5.0,
    )
    assert harness.confirm('table_3', True).accepted

    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_SUCCEEDED
    assert res.success is True
    assert res.final_state == OrderStatus.STATE_COMPLETED
    assert list(res.delivered_tables) == ['table_2', 'table_3']
    assert list(res.cancelled_tables) == []
    assert list(res.timed_out_tables) == ['table_1']
    assert harness.nav_sequence() == [
        'kitchen', 'table_1', 'table_2', 'table_3', 'kitchen', 'home'
    ]
    assert ('RETURNING_TO_KITCHEN', 'kitchen', ('table_1',), True) in harness.tray_snapshots()


def test_scenario_7_specific_table_cancellation(harness: _AssessmentHarness):
    harness.wait_idle()
    harness.set_mock_delay(0.08)
    harness.set_butler_config(
        confirm_mode='table_only', kitchen_timeout_sec=2.0, table_timeout_sec=2.0
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1', 'table_2', 'table_3'])
    # Deliver table_1, then cancel table_2 -> skip table_2 -> deliver table_3
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_1'
    )
    c_res = harness.cancel(['table_2'])
    assert c_res.accepted and list(c_res.cancelled_tables) == ['table_2']
    assert harness.confirm('table_1', True).accepted

    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_3',
        timeout_sec=5.0,
    )
    assert harness.confirm('table_3', True).accepted
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    wrapped = res_fut.result()
    res = wrapped.result
    assert wrapped.status == GoalStatus.STATUS_SUCCEEDED
    assert res.success is True
    assert res.final_state == OrderStatus.STATE_COMPLETED
    assert list(res.delivered_tables) == ['table_1', 'table_3']
    assert list(res.cancelled_tables) == ['table_2']
    assert list(res.timed_out_tables) == []
    assert harness.nav_sequence() == ['kitchen', 'table_1', 'table_3', 'kitchen', 'home']
    assert 'table_2' not in harness.nav_sequence()
    assert ('RETURNING_TO_KITCHEN', 'kitchen', ('table_2',), True) in harness.tray_snapshots()


def test_scenario_7_cancel_table2_after_delivering_table1_en_route(
    harness: _AssessmentHarness,
):
    harness.wait_idle()
    harness.set_mock_delay(0.35)
    harness.set_butler_config(
        confirm_mode='table_only', kitchen_timeout_sec=3.0, table_timeout_sec=3.0
    )
    harness.reset_capture()

    _, res_fut = harness.send_order(['table_1', 'table_2', 'table_3'])
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_1'
    )
    assert harness.confirm('table_1', True).accepted
    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_GOING_TO_TABLE
        and harness.current_status().current_target == 'table_2'
    )
    c_res = harness.cancel(['table_2'])
    assert c_res.accepted and list(c_res.cancelled_tables) == ['table_2']

    assert harness.wait_until(
        lambda: harness.current_status().state == OrderStatus.STATE_WAITING_TABLE_CONFIRM
        and harness.current_status().current_target == 'table_3',
        timeout_sec=5.0,
    )
    assert harness.confirm('table_3', True).accepted
    assert harness.wait_until(res_fut.done, timeout_sec=5.0)
    harness.wait_idle()

    res = res_fut.result().result
    assert res.success is True and res.final_state == OrderStatus.STATE_COMPLETED
    assert list(res.delivered_tables) == ['table_1', 'table_3']
    assert list(res.cancelled_tables) == ['table_2']
    assert harness.nav_sequence() == [
        'kitchen', 'table_1', 'table_2', 'table_3', 'kitchen', 'home'
    ]


def test_order_cli_scenario_selection_restores_mode(harness: _AssessmentHarness, monkeypatch):
    harness.wait_idle()
    harness.set_mock_delay(0.05)
    harness.set_butler_config(
        confirm_mode='manual', kitchen_timeout_sec=1.0, table_timeout_sec=1.0
    )
    harness.reset_capture()

    # Run butler_order CLI logic in-process with ROS_DOMAIN_ID=92 via --scenario 1
    monkeypatch.setattr(order_cli.rclpy, 'init', lambda args=None: None)
    monkeypatch.setattr(order_cli.rclpy, 'ok', lambda: False)
    monkeypatch.setattr(
        order_cli.rclpy,
        'spin_until_future_complete',
        lambda _n, fut, timeout_sec=None: _wait_for_future_on_shared_executor(fut, timeout_sec),
    )

    node_box = []
    orig_cli_node_cls = order_cli.OrderCliNode

    class _AttachedOrderCliNode(orig_cli_node_cls):
        def __init__(self):
            super().__init__()
            node_box.append(self)
            harness.executor.add_node(self)

        def destroy_node(self):
            try:
                harness.executor.remove_node(self)
            except Exception:
                pass
            return super().destroy_node()

    monkeypatch.setattr(order_cli, 'OrderCliNode', _AttachedOrderCliNode)
    order_cli.main(['--scenario', '1'])

    harness.wait_idle()
    assert harness.nav_sequence() == ['kitchen', 'table_1', 'home']
    # Original confirm_mode='manual' must be restored after CLI exits
    assert harness.butler.get_parameter('confirm_mode').get_parameter_value().string_value == (
        'manual'
    )


def _wait_for_future_on_shared_executor(fut, timeout_sec=None):
    deadline = time.monotonic() + (timeout_sec if timeout_sec is not None else 10.0)
    while not fut.done() and time.monotonic() < deadline:
        time.sleep(0.01)
