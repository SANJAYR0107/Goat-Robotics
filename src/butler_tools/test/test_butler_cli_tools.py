"""Tests for butler_tools CLI parsing, scenarios, missing server, and readiness reporting."""

import json
from pathlib import Path
import shlex
import subprocess
import sys
import threading

from butler_interfaces.action import DeliverOrder
from butler_interfaces.msg import OrderStatus
import pytest
import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from butler_tools import cancel_cli, confirm_cli, order_cli, status_cli


REPO_ROOT = Path(__file__).resolve().parents[3]


def test_scenario_to_policy_mapping_and_invalid_scenario():
    expected = {
        '1': ('auto', ['table_1']),
        '2a': ('manual', ['table_1']),
        '2b': ('table_only', ['table_1']),
        '3a': ('manual', ['table_1']),
        '3b': ('manual', ['table_2']),
        '4a': ('table_only', ['table_1']),
        '4b': ('manual', ['table_1']),
        '5': ('auto', ['table_1', 'table_2', 'table_3']),
        '6': ('table_only', ['table_1', 'table_2', 'table_3']),
        '7': ('table_only', ['table_1', 'table_2', 'table_3']),
    }
    assert set(order_cli.SCENARIO_PRESETS.keys()) == set(expected.keys())
    for sid, (mode, tables) in expected.items():
        preset = order_cli.SCENARIO_PRESETS[sid]
        assert preset['confirm_mode'] == mode
        assert preset['default_tables'] == tables

    # Invalid scenario or missing tables must fail CLI parsing cleanly with exit code 2
    with pytest.raises(SystemExit) as exc1:
        order_cli.main(['--scenario', '99'])
    assert exc1.value.code == 2

    with pytest.raises(SystemExit) as exc2:
        order_cli.main([])
    assert exc2.value.code == 2


def test_cli_argument_parsing_validation():
    with pytest.raises(SystemExit) as exc_mode:
        order_cli.main(['--tables', 'table_1', '--confirm-mode', 'invalid_mode'])
    assert exc_mode.value.code == 2

    with pytest.raises(SystemExit) as exc_policy:
        order_cli.main(['--tables', 'table_1', '--order-policy', 'random'])
    assert exc_policy.value.code == 2

    # butler_cancel requires exactly one of --tables or --all
    with pytest.raises(SystemExit) as exc_cancel_none:
        cancel_cli.main([])
    assert exc_cancel_none.value.code == 2

    with pytest.raises(SystemExit) as exc_cancel_both:
        cancel_cli.main(['--tables', 'table_1', '--all'])
    assert exc_cancel_both.value.code == 2

    # Confirm CLI helper and status formatter handle fields accurately
    msg = OrderStatus()
    msg.state = OrderStatus.STATE_WAITING_TABLE_CONFIRM
    msg.state_name = 'WAITING_TABLE_CONFIRM'
    msg.current_target = 'table_2'
    msg.carrying_food = True
    msg.remaining_wait_sec = 12.5
    msg.ordered_tables = ['table_1', 'table_2']
    msg.pending_tables = []
    msg.delivered_tables = ['table_1']
    msg.cancelled_tables = []
    msg.timed_out_tables = []
    msg.detail = 'Waiting at table_2'
    formatted = status_cli.format_status(msg)
    assert 'WAITING_TABLE_CONFIRM(4)' in formatted
    assert 'target="table_2"' in formatted
    assert 'carrying_food=True' in formatted
    assert 'wait_rem=12.5s' in formatted


def test_run_all_scenarios_script_dry_run_matches_all_10_scenarios():
    script = REPO_ROOT / 'run_all_scenarios.sh'
    assert script.exists()
    syntax = subprocess.run(['bash', '-n', str(script)], capture_output=True, text=True)
    assert syntax.returncode == 0, syntax.stderr

    expected_flags = {
        '1': ('1', [
            '--scenario', '1', '--tables', 'table_1',
            '--confirm-mode', 'auto', '--wait-ready', '10.0',
        ]),
        '2': ('2a', [
            '--scenario', '2a', '--tables', 'table_1',
            '--confirm-mode', 'manual', '--timeout', '8.0', '--wait-ready', '10.0',
        ]),
        '3': ('2b', [
            '--scenario', '2b', '--tables', 'table_1',
            '--confirm-mode', 'table_only', '--timeout', '8.0', '--wait-ready', '10.0',
        ]),
        '4': ('3a', [
            '--scenario', '3a', '--tables', 'table_1',
            '--confirm-mode', 'manual', '--timeout', '8.0', '--wait-ready', '10.0',
        ]),
        '5': ('3b', [
            '--scenario', '3b', '--tables', 'table_2',
            '--confirm-mode', 'manual', '--timeout', '15.0', '--wait-ready', '10.0',
        ]),
        '6': ('4a', [
            '--scenario', '4a', '--tables', 'table_1',
            '--confirm-mode', 'table_only', '--timeout', '20.0', '--wait-ready', '10.0',
        ]),
        '7': ('4b', [
            '--scenario', '4b', '--tables', 'table_1',
            '--confirm-mode', 'manual', '--timeout', '20.0', '--wait-ready', '10.0',
        ]),
        '8': ('5', [
            '--scenario', '5', '--tables', 'table_1', 'table_2', 'table_3',
            '--confirm-mode', 'auto', '--wait-ready', '10.0',
        ]),
        '9': ('6', [
            '--scenario', '6', '--tables', 'table_1', 'table_2', 'table_3',
            '--confirm-mode', 'table_only', '--timeout', '15.0', '--wait-ready', '10.0',
        ]),
        '10': ('7', [
            '--scenario', '7', '--tables', 'table_1', 'table_2', 'table_3',
            '--confirm-mode', 'table_only', '--timeout', '15.0', '--wait-ready', '10.0',
        ]),
    }
    for choice, (scen_id, expected_cli_args) in expected_flags.items():
        res_menu = subprocess.run(
            ['bash', str(script), '--dry-run', choice],
            capture_output=True,
            text=True,
        )
        assert res_menu.returncode == 0, res_menu.stderr
        cmd_lines = [
            ln.split('Command        :', 1)[1].strip()
            for ln in res_menu.stdout.splitlines()
            if ln.startswith('Command        :')
        ]
        assert len(cmd_lines) == 1
        expected_cmd = ['ros2', 'run', 'butler_tools', 'butler_order'] + expected_cli_args
        assert shlex.split(cmd_lines[0]) == expected_cmd

        res_id = subprocess.run(
            ['bash', str(script), '--dry-run', '--scenario', scen_id],
            capture_output=True,
            text=True,
        )
        assert res_id.returncode == 0, res_id.stderr
        assert cmd_lines[0] in res_id.stdout

    help_res = subprocess.run(['bash', str(script), '--help'], capture_output=True, text=True)
    assert help_res.returncode == 0


def test_run_all_scenarios_dry_run_matches_executed_argv(tmp_path):
    script = REPO_ROOT / 'run_all_scenarios.sh'
    capture_file = tmp_path / 'captured_argv.json'
    fake_ros2 = tmp_path / 'fake_ros2'
    fake_ros2.write_text(
        f'#!{sys.executable}\n'
        'import json, pathlib, sys\n'
        f'pathlib.Path({str(capture_file)!r}).write_text(json.dumps(sys.argv[1:]))\n',
        encoding='utf-8',
    )
    fake_ros2.chmod(0o755)

    scenarios_to_check = [
        *[str(i) for i in range(1, 11)],
        '1', '2a', '2b', '3a', '3b', '4a', '4b', '5', '6', '7',
    ]
    for idx, token in enumerate(scenarios_to_check):
        args = [token] if idx < 10 else ['--scenario', token]
        dry_res = subprocess.run(
            ['bash', str(script), '--dry-run', *args],
            capture_output=True,
            text=True,
        )
        assert dry_res.returncode == 0, dry_res.stderr
        cmd_line = next(
            ln.split('Command        :', 1)[1].strip()
            for ln in dry_res.stdout.splitlines()
            if ln.startswith('Command        :')
        )
        dry_argv = shlex.split(cmd_line)
        assert dry_argv[:4] == ['ros2', 'run', 'butler_tools', 'butler_order']

        exec_env = dict(**{'ROS2_BIN': str(fake_ros2)}, **subprocess.os.environ)
        exec_res = subprocess.run(
            ['bash', str(script), *args],
            env=exec_env,
            capture_output=True,
            text=True,
        )
        assert exec_res.returncode == 0, exec_res.stderr
        executed_argv = json.loads(capture_file.read_text(encoding='utf-8'))
        assert executed_argv == dry_argv[1:]


def test_order_cli_reports_missing_navigation_action_server(monkeypatch, capsys):
    monkeypatch.setattr(
        order_cli.ActionClient,
        'wait_for_server',
        lambda self, timeout_sec=10.0: False,
    )
    with pytest.raises(SystemExit) as exc:
        order_cli.main(['--scenario', '1'])
    assert exc.value.code == 1
    captured = capsys.readouterr()
    assert '/butler/deliver_order action server unavailable' in captured.err


def test_cli_reports_simulation_readiness_false(capsys, monkeypatch):
    rclpy.init(domain_id=96)
    stub = Node('butler_node')
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    status_pub = stub.create_publisher(OrderStatus, '/butler/status', qos)
    tray_pub = stub.create_publisher(String, '/butler/tray_status', qos)
    stub.declare_parameter('confirm_mode', 'manual')

    ActionServer(
        stub,
        DeliverOrder,
        '/butler/deliver_order',
        execute_callback=lambda gh: DeliverOrder.Result(),
        goal_callback=lambda req: GoalResponse.REJECT,
    )

    msg = OrderStatus()
    msg.state = OrderStatus.STATE_IDLE
    msg.state_name = 'IDLE'
    msg.detail = 'Waiting for Gazebo/Nav2 readiness'
    status_pub.publish(msg)

    reasons = [
        'Gazebo /gazebo node is not running yet',
        'Nav2 lifecycle not active: bt_navigator(inactive)',
    ]
    tray_pub.publish(
        String(
            data=json.dumps({
                'state': OrderStatus.STATE_IDLE,
                'state_name': 'IDLE',
                'current_target': '',
                'carrying_food': False,
                'nav_ready': False,
                'nav_not_ready_reasons': reasons,
                'detail': 'Waiting for Gazebo/Nav2 readiness',
            })
        )
    )

    executor = SingleThreadedExecutor()
    executor.add_node(stub)
    th = threading.Thread(target=executor.spin, daemon=True)
    th.start()

    orig_shutdown = rclpy.shutdown
    monkeypatch.setattr(order_cli.rclpy, 'init', lambda *a, **kw: None)
    monkeypatch.setattr(order_cli.rclpy, 'shutdown', lambda *a, **kw: None)
    monkeypatch.setattr(status_cli.rclpy, 'init', lambda *a, **kw: None)
    monkeypatch.setattr(status_cli.rclpy, 'shutdown', lambda *a, **kw: None)

    try:
        # 1) order_cli must report unready reasons to stderr, exit 2, and restore confirm_mode
        with pytest.raises(SystemExit) as exc_ord:
            order_cli.main(['--scenario', '1'])
        assert exc_ord.value.code == 2
        err_out = capsys.readouterr().err
        assert 'ORDER REJECTED: Simulation/Nav2 navigation is not ready yet:' in err_out
        for reason in reasons:
            assert reason in err_out
        assert stub.get_parameter('confirm_mode').get_parameter_value().string_value == 'manual'

        # 1b) --wait-ready times out cleanly with exit 2 and reasons when still unready
        with pytest.raises(SystemExit) as exc_wait:
            order_cli.main(['--scenario', '1', '--wait-ready', '0.4'])
        assert exc_wait.value.code == 2
        wait_err = capsys.readouterr().err
        assert 'Timed out after 0.4s waiting for readiness:' in wait_err
        assert stub.get_parameter('confirm_mode').get_parameter_value().string_value == 'manual'

        # 2) status_cli --check must exit 2 and print Nav Ready: False + Missing Checks
        with pytest.raises(SystemExit) as exc_st:
            status_cli.main(['--check'])
        assert exc_st.value.code == 2
        std_out = capsys.readouterr().out
        assert 'Nav Ready:    False' in std_out
        assert 'Missing Checks:' in std_out
        for reason in reasons:
            assert reason in std_out

        # 3) confirm_cli rejects missing service with exit 1 cleanly when /butler/confirm absent
        monkeypatch.setattr(confirm_cli.rclpy, 'init', lambda *a, **kw: None)
        monkeypatch.setattr(confirm_cli.rclpy, 'shutdown', lambda *a, **kw: None)
        monkeypatch.setattr(
            confirm_cli.Node,
            'create_client',
            lambda self, srv_t, name: type(
                '_DeadCli', (), {'wait_for_service': lambda self2, timeout_sec=10.0: False}
            )(),
        )
        with pytest.raises(SystemExit) as exc_conf:
            confirm_cli.main(['--location', 'kitchen'])
        assert exc_conf.value.code == 1
        assert '/butler/confirm service unavailable' in capsys.readouterr().err
    finally:
        executor.shutdown()
        th.join(timeout=2.0)
        stub.destroy_node()
        orig_shutdown()
