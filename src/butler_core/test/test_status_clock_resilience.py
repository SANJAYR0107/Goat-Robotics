"""Tests verifying immediate IDLE and steady-time status publishing even when /clock stops."""

import json
from pathlib import Path
import threading
import time

from butler_interfaces.msg import OrderStatus
from butler_interfaces.srv import AddOrder
import rclpy
from rclpy.clock import ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from butler_core.butler_node import ButlerNode


def test_butler_status_publishes_initial_idle_and_ticks_with_paused_sim_clock():
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'use_sim_time:=true',
            '-p',
            'readiness_mode:=disabled',
        ],
        domain_id=91,
    )
    butler = ButlerNode()
    observer = Node('status_clock_observer')

    volatile_status_msgs = []
    latched_status_msgs = []
    tray_msgs = []

    latched_qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    observer.create_subscription(
        OrderStatus, '/butler/status', volatile_status_msgs.append, 10
    )
    observer.create_subscription(
        OrderStatus, '/butler/status', latched_status_msgs.append, latched_qos
    )
    observer.create_subscription(
        String, '/butler/tray_status', tray_msgs.append, latched_qos
    )
    add_cli = observer.create_client(AddOrder, '/butler/add_order')

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(butler)
    executor.add_node(observer)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        assert butler.get_parameter('use_sim_time').get_parameter_value().bool_value is True
        assert butler._status_clock.clock_type == ClockType.STEADY_TIME

        # Wait up to 2.2s with ZERO /clock messages: must receive initial IDLE + periodic ticks
        deadline = time.monotonic() + 2.2
        while time.monotonic() < deadline:
            if (
                len(latched_status_msgs) >= 3
                and len(volatile_status_msgs) >= 2
                and len(tray_msgs) >= 3
            ):
                break
            time.sleep(0.05)

        assert len(latched_status_msgs) >= 1
        assert latched_status_msgs[0].state == OrderStatus.STATE_IDLE
        assert latched_status_msgs[0].state_name == 'IDLE'
        assert len(volatile_status_msgs) >= 2
        assert all(m.state == OrderStatus.STATE_IDLE for m in volatile_status_msgs)

        first_tray = json.loads(tray_msgs[0].data)
        assert first_tray['state'] == OrderStatus.STATE_IDLE
        assert first_tray['state_name'] == 'IDLE'
        assert first_tray['tray'] == []

        # Also verify transition update emits immediately without advancing /clock
        assert add_cli.wait_for_service(timeout_sec=3.0)
        req = AddOrder.Request()
        req.table_id = 'table_1'
        req.order_id = 'paused_clk_ord'
        fut = add_cli.call_async(req)
        t_wait = time.monotonic() + 7.0
        while not fut.done() and time.monotonic() < t_wait:
            time.sleep(0.02)
        assert fut.done() and fut.result().accepted

        t_wait = time.monotonic() + 2.0
        while time.monotonic() < t_wait:
            if any(m.state == OrderStatus.STATE_GOING_TO_KITCHEN for m in volatile_status_msgs):
                break
            time.sleep(0.02)
        assert any(m.state == OrderStatus.STATE_GOING_TO_KITCHEN for m in volatile_status_msgs)
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        observer.destroy_node()
        butler.destroy_node()
        rclpy.shutdown()


def test_sim_launch_clears_params_file_and_sets_server_required():
    sim_launch = (
        Path(__file__).resolve().parents[2]
        / 'butler_gazebo'
        / 'launch'
        / 'sim.launch.py'
    )
    text = sim_launch.read_text(encoding='utf-8')
    assert "gzserver.launch.py" in text
    assert "'params_file': ''" in text
    assert "'server_required': 'true'" in text
    assert text.count("executable='robot_state_publisher'") == 1
