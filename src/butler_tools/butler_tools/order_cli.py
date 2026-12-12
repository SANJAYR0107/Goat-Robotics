"""CLI tool to submit a DeliverOrder action goal to the butler robot."""

import argparse
import json
import sys
import time

from butler_interfaces.action import DeliverOrder
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

SCENARIO_PRESETS = {
    '1': {
        'confirm_mode': 'auto',
        'default_tables': ['table_1'],
        'description': 'Automatic delivery (home -> kitchen -> table -> home, no confirmations).',
    },
    '2a': {
        'confirm_mode': 'manual',
        'default_tables': ['table_1'],
        'description': 'Kitchen confirmation timeout (omit kitchen confirm -> direct home).',
    },
    '2b': {
        'confirm_mode': 'table_only',
        'default_tables': ['table_1'],
        'description': (
            'Table confirmation timeout (auto pickup -> omit table confirm -> kitchen -> home).'
        ),
    },
    '3a': {
        'confirm_mode': 'manual',
        'default_tables': ['table_1'],
        'description': 'Kitchen timeout (wait at kitchen, no confirm -> direct home).',
    },
    '3b': {
        'confirm_mode': 'manual',
        'default_tables': ['table_2'],
        'description': 'Table timeout (confirm kitchen, omit table confirm -> kitchen -> home).',
    },
    '4a': {
        'confirm_mode': 'table_only',
        'default_tables': ['table_1'],
        'description': (
            'Cancel while going to table (auto pickup, cancel en route -> kitchen -> home).'
        ),
    },
    '4b': {
        'confirm_mode': 'manual',
        'default_tables': ['table_1'],
        'description': 'Cancel while going to kitchen (cancel en route -> direct home).',
    },
    '5': {
        'confirm_mode': 'auto',
        'default_tables': ['table_1', 'table_2', 'table_3'],
        'description': (
            'Multiple successful deliveries (collect all -> deliver all -> direct home).'
        ),
    },
    '6': {
        'confirm_mode': 'table_only',
        'default_tables': ['table_1', 'table_2', 'table_3'],
        'description': (
            'Multi-table timeout (auto pickup, omit table_1 confirm -> confirm table_2 & table_3 '
            '-> kitchen -> home).'
        ),
    },
    '7': {
        'confirm_mode': 'table_only',
        'default_tables': ['table_1', 'table_2', 'table_3'],
        'description': (
            'Specific table cancel (auto pickup, cancel table_2 -> confirm table_1 & table_3 '
            '-> kitchen -> home).'
        ),
    },
}


class OrderCliNode(Node):
    def __init__(self):
        super().__init__('butler_order_cli')
        self.client = ActionClient(self, DeliverOrder, '/butler/deliver_order')
        self.get_params_cli = self.create_client(GetParameters, '/butler_node/get_parameters')
        self.set_params_cli = self.create_client(SetParameters, '/butler_node/set_parameters')
        self.latest_tray = None
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, '/butler/tray_status', self._on_tray, qos)

    def _on_tray(self, msg: String):
        try:
            self.latest_tray = json.loads(msg.data)
        except Exception:
            pass

    def _is_external_executor(self) -> bool:
        attached = self.executor
        return attached is not None and attached is not rclpy.get_global_executor()

    def _step_callbacks(self, sleep_sec: float = 0.05):
        if self._is_external_executor():
            time.sleep(min(sleep_sec, 0.02))
            return
        rclpy.spin_once(self, timeout_sec=sleep_sec)

    def refresh_readiness_snapshot(self, timeout_sec: float = 0.8):
        deadline = time.monotonic() + timeout_sec
        while self.latest_tray is None and time.monotonic() < deadline:
            self._step_callbacks(0.05)
        if not self._is_external_executor():
            for _ in range(5):
                rclpy.spin_once(self, timeout_sec=0.02)
        return self.latest_tray

    def wait_until_ready(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        while time.monotonic() < deadline:
            snap = self.latest_tray
            if snap is not None and snap.get('nav_ready', False) is True:
                return True
            self._step_callbacks(0.1)
        snap = self.latest_tray
        return snap is not None and snap.get('nav_ready', False) is True

    def get_butler_string_params(self, names):
        if not self.get_params_cli.wait_for_service(timeout_sec=5.0):
            return None
        req = GetParameters.Request()
        req.names = list(names)
        fut = self.get_params_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        if not fut.done() or fut.result() is None:
            return None
        return {name: val.string_value for name, val in zip(names, fut.result().values)}

    def set_butler_string_params(self, mapping):
        if not mapping:
            return True, 'OK'
        if not self.set_params_cli.wait_for_service(timeout_sec=5.0):
            return False, '/butler_node/set_parameters service unavailable.'
        req = SetParameters.Request()
        for name, str_val in mapping.items():
            pv = ParameterValue(
                type=ParameterType.PARAMETER_STRING,
                string_value=str(str_val),
            )
            req.parameters.append(Parameter(name=name, value=pv))
        fut = self.set_params_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        if not fut.done() or fut.result() is None:
            return False, 'Timed out calling /butler_node/set_parameters.'
        for res in fut.result().results:
            if not res.successful:
                return False, res.reason or 'Failed to update parameter.'
        return True, 'OK'


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Submit a delivery order to the Restaurant Butler.'
    )
    parser.add_argument(
        '--tables',
        nargs='+',
        default=None,
        help='Ordered table IDs, e.g. --tables table_1 table_2 (optional if --scenario set).',
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=0.0,
        help='Optional confirmation timeout override in seconds (0 = node default).',
    )
    parser.add_argument(
        '--confirm-mode',
        choices=['manual', 'auto', 'kitchen_only', 'table_only'],
        default=None,
        help=(
            'Confirmation policy for this order: '
            '"manual" (kitchen + tables), "auto" (no confirmations required), '
            '"kitchen_only" (kitchen confirm, auto table delivery), '
            '"table_only" (auto kitchen pickup, table confirmations).'
        ),
    )
    parser.add_argument(
        '--order-policy',
        choices=['shortest', 'received'],
        default=None,
        help='Optional table visitation ordering policy for this order.',
    )
    parser.add_argument(
        '--scenario',
        choices=list(SCENARIO_PRESETS.keys()),
        default=None,
        help=(
            'Select an internal scenario execution ID mapping to the 7 assessment scenarios '
            '(1, 2a, 2b, 3a, 3b, 4a, 4b, 5, 6, 7).'
        ),
    )
    parser.add_argument(
        '--wait-ready',
        type=float,
        default=0.0,
        help='Optional seconds to wait for Gazebo/Nav2 readiness before sending the goal.',
    )
    parser.add_argument(
        '--no-wait',
        action='store_true',
        help='Exit immediately after goal acceptance without waiting for completion.',
    )
    parsed, ros_args = parser.parse_known_args(args)

    preset = SCENARIO_PRESETS.get(parsed.scenario) if parsed.scenario else None
    tables = parsed.tables if parsed.tables is not None else (
        list(preset['default_tables']) if preset else None
    )
    if not tables:
        parser.error('--tables is required unless --scenario is specified.')

    confirm_mode = parsed.confirm_mode or (preset['confirm_mode'] if preset else None)
    param_overrides = {}
    if confirm_mode is not None:
        param_overrides['confirm_mode'] = confirm_mode
    if parsed.order_policy is not None:
        param_overrides['table_order_policy'] = parsed.order_policy

    rclpy.init(args=ros_args)
    node = OrderCliNode()
    saved_params = None

    try:
        if not node.client.wait_for_server(timeout_sec=10.0):
            print('ERROR: /butler/deliver_order action server unavailable.', file=sys.stderr)
            sys.exit(1)

        if parsed.wait_ready > 0.0:
            if not node.wait_until_ready(parsed.wait_ready):
                snap = node.refresh_readiness_snapshot(0.3) or {}
                reasons = snap.get('nav_not_ready_reasons', ['unknown'])
                print(
                    f'ERROR: Timed out after {parsed.wait_ready:.1f}s waiting for readiness: '
                    f'{reasons}',
                    file=sys.stderr,
                )
                sys.exit(2)
        else:
            snap = node.refresh_readiness_snapshot(0.25)
            if snap is not None and not snap.get('nav_ready', True):
                reasons = snap.get('nav_not_ready_reasons', [])
                print(
                    'ORDER REJECTED: Simulation/Nav2 navigation is not ready yet:',
                    file=sys.stderr,
                )
                for r in reasons:
                    print(f'  - {r}', file=sys.stderr)
                print(
                    'Wait for startup to complete, check "ros2 run butler_tools butler_status '
                    '--check", and retry.',
                    file=sys.stderr,
                )
                sys.exit(2)

        if param_overrides:
            saved_params = node.get_butler_string_params(list(param_overrides.keys()))
            ok_set, msg_set = node.set_butler_string_params(param_overrides)
            if not ok_set:
                print(f'ERROR setting /butler_node parameters: {msg_set}', file=sys.stderr)
                sys.exit(1)

        if preset is not None:
            print(f'[SCENARIO {parsed.scenario}] {preset["description"]}')
        if param_overrides:
            print(f'[CONFIG] {param_overrides}')

        goal = DeliverOrder.Goal()
        goal.table_ids = tables
        goal.confirm_timeout_sec = float(parsed.timeout)

        last_state = [None]
        first_feedback_seen = [False]

        def feedback_cb(fb_msg):
            first_feedback_seen[0] = True
            st = fb_msg.feedback.status
            key = (
                st.state_name,
                st.current_target,
                bool(st.carrying_food),
                tuple(st.delivered_tables),
                tuple(st.cancelled_tables),
                tuple(st.timed_out_tables),
                tuple(st.pending_tables),
            )
            if key != last_state[0]:
                last_state[0] = key
                print(
                    f'[FEEDBACK] state={st.state_name} target={st.current_target} '
                    f'carrying_food={st.carrying_food} delivered={list(st.delivered_tables)} '
                    f'cancelled={list(st.cancelled_tables)} '
                    f'timed_out={list(st.timed_out_tables)} '
                    f'pending={list(st.pending_tables)} | {st.detail}'
                )

        send_future = node.client.send_goal_async(goal, feedback_callback=feedback_cb)
        rclpy.spin_until_future_complete(node, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            snap = node.refresh_readiness_snapshot(0.8) or {}
            if snap and not snap.get('nav_ready', True):
                reasons = snap.get('nav_not_ready_reasons', [])
                print(
                    'ORDER REJECTED: Simulation/Nav2 navigation is not ready yet:',
                    file=sys.stderr,
                )
                for r in reasons:
                    print(f'  - {r}', file=sys.stderr)
                print(
                    'Wait for startup to complete, check "ros2 run butler_tools butler_status '
                    '--check", and retry.',
                    file=sys.stderr,
                )
            else:
                detail = snap.get('detail', 'Another order may be active or table ID is invalid.')
                print(f'ORDER REJECTED by butler_node: {detail}', file=sys.stderr)
            sys.exit(2)

        print(f'Order accepted for tables: {tables}')
        if parsed.no_wait:
            # Wait briefly for ButlerNode._begin_trip() to snapshot overrides before restoring
            if param_overrides:
                deadline = time.monotonic() + 2.0
                while not first_feedback_seen[0] and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
            return

        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, res_future)
        wrapped = res_future.result()
        res = wrapped.result
        print(
            f'[RESULT] status={wrapped.status} success={res.success} '
            f'final_state={res.final_state} delivered={list(res.delivered_tables)} '
            f'cancelled={list(res.cancelled_tables)} '
            f'timed_out={list(res.timed_out_tables)} | {res.summary}'
        )
    finally:
        if saved_params and all(saved_params.values()):
            try:
                node.set_butler_string_params(saved_params)
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
