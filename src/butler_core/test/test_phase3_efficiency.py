"""Phase 3 tests: shortest-path routing, per-location timeouts, preemption, and race safety."""

from pathlib import Path
import threading
import time
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from butler_interfaces.msg import OrderStatus
import yaml

from butler_core.butler_engine import (
    ButlerEngine,
    ButlerState,
    NavigateAction,
    StartTimerAction,
)
from butler_core.confirmation_manager import ConfirmationManager
from butler_core.order_manager import OrderManager
from butler_core.state_machine import ButlerStateMachine


RESTAURANT_COORDS = {
    'home': (-4.50, -3.60),
    'kitchen': (-3.40, 3.30),
    'table_1': (-0.55, 2.80),
    'table_2': (2.45, 0.20),
    'table_3': (-0.55, -2.80),
}


class FakeTimer:
    def __init__(self, period_sec, cb):
        self.period_sec = period_sec
        self.cb = cb
        self.canceled = False

    def cancel(self):
        self.canceled = True

    def fire(self):
        if not self.canceled:
            self.cb()


class FakeLogger:
    def info(self, msg):
        del msg

    def warn(self, msg):
        del msg

    def error(self, msg):
        del msg


class FakeClock:
    def now(self):
        return SimpleNamespace(to_msg=lambda: Time(sec=1, nanosec=0))


class FakeNode:
    def __init__(self):
        self.timers = []

    def create_timer(self, period, cb, callback_group=None):
        del callback_group
        timer = FakeTimer(period, cb)
        self.timers.append(timer)
        return timer

    def destroy_timer(self, timer):
        timer.cancel()

    def get_logger(self):
        return FakeLogger()

    def get_clock(self):
        return FakeClock()


class AsyncCancelNavClient:
    """Simulates real Nav2 async cancel_goal_async -> CANCELED -> replacement dispatch."""

    def __init__(self):
        self.sent_goals = []
        self.cancel_calls = 0
        self._active = None
        self._canceling = False
        self._queued = None

    def location_coords(self):
        return dict(RESTAURANT_COORDS)

    def send_goal(self, location_name, on_done):
        if self._canceling or self._active is not None:
            self._queued = (location_name, on_done)
            return True
        self.sent_goals.append(location_name)
        self._active = (location_name, on_done)
        return True

    def cancel_active_goal(self):
        self.cancel_calls += 1
        self._queued = None
        if self._active is not None:
            self._canceling = True
            return True
        return False

    def finish_cancel(self):
        assert self._active is not None
        loc, _ = self._active
        self._active = None
        self._canceling = False
        if self._queued is not None:
            q_loc, q_cb = self._queued
            self._queued = None
            self.send_goal(q_loc, q_cb)
        return loc

    def complete_current(self, success=True):
        assert self._active is not None
        loc, cb = self._active
        self._active = None
        st = GoalStatus.STATUS_SUCCEEDED if success else GoalStatus.STATUS_ABORTED
        cb(success, st, f'Done {loc}')


def _last_nav(actions):
    navs = [a for a in actions if isinstance(a, NavigateAction)]
    return navs[-1] if navs else None


def test_shortest_vs_received_table_order_policy():
    eng_short = ButlerEngine(
        ['table_1', 'table_2', 'table_3'],
        table_order_policy='shortest',
        location_coords=RESTAURANT_COORDS,
    )
    ok, _, actions = eng_short.start_order(['table_3', 'table_1', 'table_2'])
    assert ok
    eng_short.on_nav_result(_last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng_short.on_confirm('kitchen', True)

    visited = []
    while eng_short.state() == ButlerState.GOING_TO_TABLE:
        nav = _last_nav(actions)
        visited.append(nav.location)
        eng_short.on_nav_result(nav.nav_seq, nav.location, True, 'OK')
        _, _, actions = eng_short.on_confirm(nav.location, True)
    assert visited == ['table_1', 'table_2', 'table_3']

    eng_fifo = ButlerEngine(
        ['table_1', 'table_2', 'table_3'],
        table_order_policy='received',
        location_coords=RESTAURANT_COORDS,
    )
    ok, _, actions = eng_fifo.start_order(['table_3', 'table_1', 'table_2'])
    assert ok
    eng_fifo.on_nav_result(_last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng_fifo.on_confirm('kitchen', True)

    visited_fifo = []
    while eng_fifo.state() == ButlerState.GOING_TO_TABLE:
        nav = _last_nav(actions)
        visited_fifo.append(nav.location)
        eng_fifo.on_nav_result(nav.nav_seq, nav.location, True, 'OK')
        _, _, actions = eng_fifo.on_confirm(nav.location, True)
    assert visited_fifo == ['table_3', 'table_1', 'table_2']


def test_per_location_timeouts_and_yaml_schema():
    params_path = Path(__file__).resolve().parent.parent / 'config' / 'butler_params.yaml'
    data = yaml.safe_load(params_path.read_text(encoding='utf-8'))
    ros_params = data['butler_node']['ros__parameters']
    assert 'kitchen_timeout_sec' in ros_params
    assert 'table_timeout_sec' in ros_params
    assert ros_params['table_order_policy'] in ('shortest', 'received')

    eng = ButlerEngine(
        ['table_1', 'table_2', 'table_3'],
        kitchen_timeout_sec=0.15,
        table_timeout_sec=0.35,
    )
    _, _, actions = eng.start_order(['table_1'])
    actions = eng.on_nav_result(_last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    k_timer = [a for a in actions if isinstance(a, StartTimerAction)][0]
    assert k_timer.timeout_sec == 0.15

    _, _, actions = eng.on_confirm('kitchen', True)
    actions = eng.on_nav_result(_last_nav(actions).nav_seq, 'table_1', True, 'OK')
    t_timer = [a for a in actions if isinstance(a, StartTimerAction)][0]
    assert t_timer.timeout_sec == 0.35

    stale_actions = eng.on_timeout('table_1', wait_seq=k_timer.wait_seq)
    assert stale_actions == []
    assert eng.state() == ButlerState.WAITING_TABLE_CONFIRM


def test_timeout_and_confirm_race_has_single_winner():
    for idx in range(25):
        node = FakeNode()
        om = OrderManager(['table_1', 'table_2', 'table_3'])
        cm = ConfirmationManager(node)
        nav = AsyncCancelNavClient()
        results = []
        sm = ButlerStateMachine(
            node=node,
            order_manager=om,
            confirmation_manager=cm,
            nav_client=nav,
            kitchen_timeout_sec=0.2,
            table_timeout_sec=0.2,
            on_order_complete=lambda ok, st, summary: results.append((ok, st, summary)),
        )
        try:
            assert sm.start_order(['table_1'])[0]
            nav.complete_current(True)
            assert sm.state() == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM
            timer = node.timers[-1]

            confirm_res = []
            barrier = threading.Barrier(2)

            def do_confirm():
                barrier.wait()
                confirm_res.append(sm.handle_confirm('kitchen', True))

            def do_timeout():
                barrier.wait()
                timer.fire()

            t1 = threading.Thread(target=do_confirm)
            t2 = threading.Thread(target=do_timeout)
            if idx % 2 == 0:
                t1.start()
                t2.start()
            else:
                t2.start()
                t1.start()
            t1.join(timeout=2.0)
            t2.join(timeout=2.0)

            accepted = confirm_res[0][0]
            if accepted:
                assert nav.sent_goals[-1] == 'table_1', f'iter {idx}'
                assert sm.state() == OrderStatus.STATE_GOING_TO_TABLE
                assert om.snapshot().carrying_food is True
            else:
                assert nav.sent_goals[-1] == 'home', f'iter {idx}'
                assert sm.state() == OrderStatus.STATE_RETURNING_HOME
                assert om.snapshot().carrying_food is False
        finally:
            sm.shutdown()


def test_preemptive_cancel_queues_recovery_until_nav_cancel_completes():
    node = FakeNode()
    om = OrderManager(['table_1', 'table_2', 'table_3'])
    cm = ConfirmationManager(node)
    nav = AsyncCancelNavClient()
    results = []
    sm = ButlerStateMachine(
        node=node,
        order_manager=om,
        confirmation_manager=cm,
        nav_client=nav,
        on_order_complete=lambda ok, st, summary: results.append((ok, st, summary)),
    )
    try:
        assert sm.start_order(['table_1'])[0]
        nav.complete_current(True)
        assert sm.handle_confirm('kitchen', True)[0]
        assert nav.sent_goals == ['kitchen', 'table_1']

        t0 = time.monotonic()
        accepted, cancelled, _ = sm.handle_cancel([])
        dt = time.monotonic() - t0
        assert dt < 0.2
        assert accepted and cancelled == ['table_1']
        assert nav.cancel_calls == 1
        # Replacement 'kitchen' goal held only until active nav finishes canceling
        assert nav.sent_goals == ['kitchen', 'table_1']

        canceled_loc = nav.finish_cancel()
        assert canceled_loc == 'table_1'
        assert nav.sent_goals == ['kitchen', 'table_1', 'kitchen']

        nav.complete_current(True)
        nav.complete_current(True)
        assert results[-1][1] == OrderStatus.STATE_CANCELLED
    finally:
        sm.shutdown()
