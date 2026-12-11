"""Phase 6 tests: Nav2 cancel-result watchdog timeout, retry, error freeze, and late safety."""

from pathlib import Path
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from butler_interfaces.action import DeliverOrder
from butler_interfaces.msg import OrderStatus
from butler_interfaces.srv import CancelTables
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
import yaml

from butler_core.confirmation_manager import ConfirmationManager
from butler_core.mock_nav_server import MockNavServer
from butler_core.navigation_client import NavigationClient
from butler_core.order_manager import OrderManager
from butler_core.state_machine import ButlerStateMachine
from butler_core.butler_node import ButlerNode


LOCATIONS_YAML = (
    Path(__file__).resolve().parents[2]
    / 'butler_navigation'
    / 'config'
    / 'locations.yaml'
)
PARAMS_YAML = (
    Path(__file__).resolve().parents[1]
    / 'config'
    / 'butler_params.yaml'
)


class _FakeFuture:
    def __init__(self):
        self._callbacks = []
        self._done = False
        self._result = None

    def add_done_callback(self, cb):
        self._callbacks.append(cb)
        if self._done:
            cb(self)

    def resolve(self, result):
        self._result = result
        self._done = True
        for cb in list(self._callbacks):
            cb(self)

    def result(self):
        return self._result


class _FakeGoalHandle:
    def __init__(self, target_goal, accepted=True):
        self.target_goal = target_goal
        self.accepted = accepted
        self.cancel_calls = 0
        self.result_future = _FakeFuture()
        self.cancel_futures = []

    def cancel_goal_async(self):
        self.cancel_calls += 1
        fut = _FakeFuture()
        self.cancel_futures.append(fut)
        return fut

    def get_result_async(self):
        return self.result_future


class _FakeActionClient:
    def __init__(self, node, action_type, action_name, callback_group=None):
        del node, action_type, action_name, callback_group
        self.ready = True
        self.sent_requests = []
        self.send_futures = []
        self.goal_handles = []

    def server_is_ready(self):
        return self.ready

    def wait_for_server(self, timeout_sec=5.0):
        del timeout_sec
        return self.ready

    def send_goal_async(self, goal):
        self.sent_requests.append(goal)
        fut = _FakeFuture()
        self.send_futures.append(fut)
        return fut

    def accept_latest(self):
        gh = _FakeGoalHandle(self.sent_requests[-1], accepted=True)
        self.goal_handles.append(gh)
        self.send_futures[-1].resolve(gh)
        return gh


class _FakeTimer:
    def __init__(self, period_sec, cb):
        self.period_sec = period_sec
        self.cb = cb
        self.canceled = False

    def cancel(self):
        self.canceled = True

    def fire(self, force=False):
        if force or not self.canceled:
            self.cb()


class _FakeLogger:
    def __init__(self):
        self.warnings = []
        self.errors = []

    def info(self, msg):
        del msg

    def warn(self, msg):
        self.warnings.append(msg)

    def error(self, msg):
        self.errors.append(msg)


class _FakeClock:
    def now(self):
        return SimpleNamespace(nanoseconds=1_000_000_000, to_msg=lambda: Time(sec=1, nanosec=0))


class _FakeNode:
    def __init__(self):
        self.timers = []
        self.logger = _FakeLogger()
        self.clock = _FakeClock()

    def create_timer(self, period, cb, callback_group=None):
        del callback_group
        t = _FakeTimer(period, cb)
        self.timers.append(t)
        return t

    def destroy_timer(self, timer):
        timer.cancel()

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return self.clock


def _make_watchdog_harness(monkeypatch, cancel_timeout_sec=0.5):
    fake_clients = []

    def _ac_factory(node, action_type, action_name, callback_group=None):
        client = _FakeActionClient(node, action_type, action_name, callback_group)
        fake_clients.append(client)
        return client

    monkeypatch.setattr('butler_core.navigation_client.ActionClient', _ac_factory)

    node = _FakeNode()
    nav = NavigationClient(
        node=node,
        locations_file=str(LOCATIONS_YAML),
        cancel_result_timeout_sec=cancel_timeout_sec,
    )
    om = OrderManager(['table_1', 'table_2', 'table_3'])
    cm = ConfirmationManager(node)
    results = []
    statuses = []
    sm = ButlerStateMachine(
        node=node,
        order_manager=om,
        confirmation_manager=cm,
        nav_client=nav,
        on_status_change=lambda st: statuses.append(st),
        on_order_complete=lambda ok, st, s: results.append((ok, st, s)),
    )
    return node, fake_clients[0], nav, sm, results, statuses


def _complete_gh(gh, status=GoalStatus.STATUS_SUCCEEDED):
    gh.result_future.resolve(SimpleNamespace(status=status))


def test_yaml_contains_default_cancel_result_timeout():
    data = yaml.safe_load(PARAMS_YAML.read_text(encoding='utf-8'))
    assert data['butler_node']['ros__parameters']['cancel_result_timeout_sec'] == 5.0


def test_watchdog_result_before_timeout_and_no_early_replacement(monkeypatch):
    node, ac, nav, sm, results, _ = _make_watchdog_harness(monkeypatch, cancel_timeout_sec=2.5)
    try:
        assert sm.start_order(['table_1'])[0]
        assert len(ac.sent_requests) == 1
        gh_kitchen = ac.accept_latest()

        ok, cancelled, _ = sm.handle_cancel([])
        assert ok and cancelled == ['table_1']
        assert gh_kitchen.cancel_calls == 1
        assert nav.is_canceling()

        # Watchdog timer started with configured period; replacement 'home' NOT sent yet
        assert len(node.timers) == 1
        assert node.timers[0].period_sec == 2.5
        assert len(ac.sent_requests) == 1
        assert nav.has_queued_goal()

        # Cancel result arrives BEFORE timeout
        _complete_gh(gh_kitchen, GoalStatus.STATUS_CANCELED)
        assert node.timers[0].canceled
        assert len(ac.sent_requests) == 2

        # Duplicate late result and invalidated stale timer fire are both safe no-ops
        _complete_gh(gh_kitchen, GoalStatus.STATUS_CANCELED)
        node.timers[0].fire(force=True)
        assert gh_kitchen.cancel_calls == 1
        assert not nav.has_cancel_error()

        gh_home = ac.accept_latest()
        _complete_gh(gh_home, GoalStatus.STATUS_SUCCEEDED)
        assert results == [
            (
                False,
                OrderStatus.STATE_CANCELLED,
                "Order cancelled (['table_1']). Returned safely home.",
            )
        ]
    finally:
        sm.shutdown()


def test_watchdog_first_timeout_retries_cancel_once_then_dispatches_recovery(monkeypatch):
    node, ac, nav, sm, results, _ = _make_watchdog_harness(monkeypatch, cancel_timeout_sec=0.25)
    try:
        assert sm.start_order(['table_1'])[0]
        gh_kitchen = ac.accept_latest()
        assert sm.handle_cancel([])[0]
        assert gh_kitchen.cancel_calls == 1
        assert len(ac.sent_requests) == 1

        # First watchdog timeout fires -> warns, retries cancel once, restarts watchdog
        t1 = node.timers[-1]
        t1.fire()
        assert gh_kitchen.cancel_calls == 2
        assert nav.cancel_retry_count() == 1
        assert len(node.logger.warnings) == 1
        assert len(node.timers) == 2
        assert len(ac.sent_requests) == 1

        # Cancel result arrives after retry (late cancel result before 2nd timeout)
        t2 = node.timers[-1]
        _complete_gh(gh_kitchen, GoalStatus.STATUS_CANCELED)
        assert t2.canceled
        assert len(ac.sent_requests) == 2

        # Stale timeout #2 and duplicate result are ignored safely
        t2.fire(force=True)
        _complete_gh(gh_kitchen, GoalStatus.STATUS_CANCELED)
        assert gh_kitchen.cancel_calls == 2
        assert not nav.has_cancel_error()

        gh_home = ac.accept_latest()
        _complete_gh(gh_home, GoalStatus.STATUS_SUCCEEDED)
        assert len(results) == 1 and results[0][1] == OrderStatus.STATE_CANCELLED
    finally:
        sm.shutdown()


def test_watchdog_second_timeout_explicit_error_freezes_and_handles_late_result(monkeypatch):
    node, ac, nav, sm, results, statuses = _make_watchdog_harness(
        monkeypatch, cancel_timeout_sec=0.25
    )
    try:
        assert sm.start_order(['table_1'])[0]
        gh_kitchen = ac.accept_latest()
        assert sm.handle_cancel([])[0]
        assert len(ac.sent_requests) == 1

        # Timeout 1 -> retry once
        node.timers[-1].fire()
        assert gh_kitchen.cancel_calls == 2

        # Timeout 2 -> explicit FAILED error, pending recovery cleared/frozen, NO replacement sent
        node.timers[-1].fire()
        assert nav.has_cancel_error()
        assert not nav.has_queued_goal()
        assert len(ac.sent_requests) == 1
        assert len(node.logger.errors) >= 1
        assert sm.state() == OrderStatus.STATE_FAILED
        assert statuses[-1].state == OrderStatus.STATE_FAILED
        assert len(results) == 1
        assert results[0][0] is False and results[0][1] == OrderStatus.STATE_FAILED

        # Must refuse dispatching any new Nav2 goal while cancel error is active
        assert not sm.start_order(['table_2'])[0]
        assert not sm.handle_add_order('table_2')[0]
        assert len(ac.sent_requests) == 1

        # Very late cancel result arriving AFTER second timeout -> safely ignored once
        _complete_gh(gh_kitchen, GoalStatus.STATUS_CANCELED)
        _complete_gh(gh_kitchen, GoalStatus.STATUS_CANCELED)
        assert len(ac.sent_requests) == 1
        assert len(results) == 1
        assert sm.state() == OrderStatus.STATE_FAILED
    finally:
        sm.shutdown()


def test_ros_cancel_watchdog_retry_and_second_timeout_over_dds():
    import threading
    import time

    rclpy.init(domain_id=89)
    client = Node('phase6_watchdog_ros_client')
    mock_nav = MockNavServer(arrival_delay_sec=2.5, drop_cancel_count=1)
    butler = ButlerNode()
    butler._nav_client._cancel_result_timeout_sec = 0.25

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(mock_nav)
    executor.add_node(butler)
    executor.add_node(client)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    deliver_cli = ActionClient(client, DeliverOrder, '/butler/deliver_order')
    cancel_cli = client.create_client(CancelTables, '/butler/cancel')
    latest = [None]
    client.create_subscription(
        OrderStatus, '/butler/status', lambda m: latest.__setitem__(0, m), 20
    )

    def spin_until(pred, timeout_sec=10.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if pred():
                return True
            time.sleep(0.02)
        return pred()

    try:
        assert spin_until(
            lambda: deliver_cli.server_is_ready() and cancel_cli.service_is_ready()
        )
        # Part A: drop_cancel_count=1 -> first cancel rejected, retry #1 succeeds, recovers home
        mock_nav._delay_sec = 1.5
        g1 = DeliverOrder.Goal(table_ids=['table_1'], confirm_timeout_sec=5.0)
        fut1 = deliver_cli.send_goal_async(g1)
        assert spin_until(fut1.done)
        gh1 = fut1.result()
        assert gh1.accepted
        res1_fut = gh1.get_result_async()

        # Ensure GoingToKitchen before canceling
        assert spin_until(
            lambda: latest[0] is not None
            and latest[0].state == OrderStatus.STATE_GOING_TO_KITCHEN
        )
        c_fut = gh1.cancel_goal_async()
        assert spin_until(c_fut.done)
        # Next goal ('home') completes quickly after cancel retry succeeds
        mock_nav._delay_sec = 0.05
        assert spin_until(res1_fut.done, timeout_sec=5.0)
        res1 = res1_fut.result().result
        assert res1.final_state == OrderStatus.STATE_CANCELLED

        # Part B: drop_cancel_count=2 -> both cancels rejected, 2nd timeout aborts DeliverOrder
        assert spin_until(
            lambda: latest[0] is not None and latest[0].state == OrderStatus.STATE_IDLE
        )
        mock_nav._delay_sec = 2.0
        mock_nav._drop_cancel_remaining = 2
        butler._nav_client._cancel_result_timeout_sec = 0.15

        g2 = DeliverOrder.Goal(table_ids=['table_1'], confirm_timeout_sec=5.0)
        fut2 = deliver_cli.send_goal_async(g2)
        assert spin_until(fut2.done)
        gh2 = fut2.result()
        assert gh2.accepted
        res2_fut = gh2.get_result_async()

        assert spin_until(
            lambda: latest[0] is not None
            and latest[0].state == OrderStatus.STATE_GOING_TO_KITCHEN
        )
        c_fut2 = gh2.cancel_goal_async()
        assert spin_until(c_fut2.done)
        assert spin_until(res2_fut.done, timeout_sec=5.0)

        wrapped2 = res2_fut.result()
        assert wrapped2.status == GoalStatus.STATUS_ABORTED
        assert wrapped2.result.success is False
        assert wrapped2.result.final_state == OrderStatus.STATE_FAILED
        assert latest[0].state == OrderStatus.STATE_FAILED
    finally:
        with mock_nav._lock:
            for ev in mock_nav._active_cancel_events.values():
                ev.set()
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        client.destroy_node()
        butler.destroy_node()
        mock_nav.destroy_node()
        rclpy.shutdown()
