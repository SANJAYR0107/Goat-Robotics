"""Unit tests for butler_core order manager, confirmation manager, and state machine."""

from types import SimpleNamespace
from builtin_interfaces.msg import Time
from action_msgs.msg import GoalStatus
from butler_interfaces.msg import OrderStatus

from butler_core.confirmation_manager import ConfirmationManager
from butler_core.order_manager import OrderManager
from butler_core.state_machine import ButlerStateMachine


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
    def info(self, msg): pass
    def warn(self, msg): pass
    def error(self, msg): pass


class FakeClock:
    def now(self):
        return SimpleNamespace(to_msg=lambda: Time(sec=1, nanosec=0))


class FakeNode:
    def __init__(self):
        self.timers = []

    def create_timer(self, period, cb, callback_group=None):
        t = FakeTimer(period, cb)
        self.timers.append(t)
        return t

    def destroy_timer(self, timer):
        timer.cancel()

    def get_logger(self):
        return FakeLogger()

    def get_clock(self):
        return FakeClock()


class FakeNavClient:
    def __init__(self):
        self.sent_goals = []
        self.cancel_calls = 0
        self._pending = None

    def send_goal(self, location_name, on_done):
        self.sent_goals.append(location_name)
        self._pending = (location_name, on_done)
        return True

    def cancel_active_goal(self):
        self.cancel_calls += 1
        if self._pending is not None:
            loc, cb = self._pending
            self._pending = None
            cb(False, GoalStatus.STATUS_CANCELED, f'Canceled {loc}')
            return True
        return False

    def complete_current(self, success=True):
        assert self._pending is not None, 'No pending nav goal to complete'
        loc, cb = self._pending
        self._pending = None
        status = GoalStatus.STATUS_SUCCEEDED if success else GoalStatus.STATUS_ABORTED
        cb(success, status, f'Done {loc}')


def make_harness(timeout=10.0):
    node = FakeNode()
    om = OrderManager(['table_1', 'table_2', 'table_3'])
    cm = ConfirmationManager(node)
    nav = FakeNavClient()
    results = []
    sm = ButlerStateMachine(
        node=node,
        order_manager=om,
        confirmation_manager=cm,
        nav_client=nav,
        default_confirm_timeout_sec=timeout,
        on_order_complete=lambda ok, st, summary: results.append((ok, st, summary)),
    )
    return node, om, cm, nav, sm, results


def test_scenario_1_single_table_delivery():
    _, om, _, nav, sm, results = make_harness()
    ok, _ = sm.start_order(['table_1'])
    assert ok
    assert nav.sent_goals == ['kitchen']
    assert sm.state() == OrderStatus.STATE_GOING_TO_KITCHEN

    nav.complete_current(True)
    assert sm.state() == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM
    # Reject busy concurrent order
    busy_ok, _ = sm.start_order(['table_2'])
    assert not busy_ok

    # Duplicate/wrong location confirmation rejected; valid accepted
    bad_ok, _ = sm.handle_confirm('table_1', True)
    assert not bad_ok
    c_ok, _ = sm.handle_confirm('kitchen', True)
    assert c_ok
    assert om.snapshot().carrying_food is True
    assert nav.sent_goals == ['kitchen', 'table_1']

    nav.complete_current(True)
    assert sm.state() == OrderStatus.STATE_WAITING_TABLE_CONFIRM
    assert sm.handle_confirm('table_1', True)[0]
    # Duplicate confirmation must fail
    assert not sm.handle_confirm('table_1', True)[0]

    assert nav.sent_goals == ['kitchen', 'table_1', 'home']
    nav.complete_current(True)
    assert sm.state() == OrderStatus.STATE_IDLE
    assert results[-1][0] is True
    assert results[-1][1] == OrderStatus.STATE_COMPLETED
    assert sm.transitions() == [
        'IDLE',
        'GOING_TO_KITCHEN',
        'WAITING_KITCHEN_CONFIRM',
        'GOING_TO_TABLE',
        'WAITING_TABLE_CONFIRM',
        'RETURNING_HOME',
        'COMPLETED',
    ]


def test_scenario_2_kitchen_timeout():
    node, om, _, nav, sm, results = make_harness()
    assert sm.start_order(['table_1'])[0]
    nav.complete_current(True)
    assert sm.state() == OrderStatus.STATE_WAITING_KITCHEN_CONFIRM

    node.timers[-1].fire()
    assert om.snapshot().carrying_food is False
    assert nav.sent_goals == ['kitchen', 'home']
    nav.complete_current(True)
    assert results[-1][0] is False
    assert results[-1][1] == OrderStatus.STATE_FAILED


def test_scenario_3_table_timeout_returns_via_kitchen():
    node, _, _, nav, sm, results = make_harness()
    assert sm.start_order(['table_2'])[0]
    nav.complete_current(True)
    assert sm.handle_confirm('kitchen', True)[0]
    nav.complete_current(True)
    assert sm.state() == OrderStatus.STATE_WAITING_TABLE_CONFIRM

    node.timers[-1].fire()
    assert nav.sent_goals == ['kitchen', 'table_2', 'kitchen']
    nav.complete_current(True)
    assert nav.sent_goals == ['kitchen', 'table_2', 'kitchen', 'home']
    nav.complete_current(True)
    assert results[-1][0] is False
    assert results[-1][1] == OrderStatus.STATE_FAILED


def test_scenario_4_cancel_before_kitchen_pickup():
    _, _, _, nav, sm, results = make_harness()
    assert sm.start_order(['table_1'])[0]
    accepted, cancelled, _ = sm.handle_cancel([])
    assert accepted and cancelled == ['table_1']
    assert nav.cancel_calls == 1
    assert nav.sent_goals == ['kitchen', 'home']
    nav.complete_current(True)
    assert results[-1][0] is False
    assert results[-1][1] == OrderStatus.STATE_CANCELLED


def test_scenario_5_cancel_after_kitchen_pickup():
    _, _, _, nav, sm, results = make_harness()
    assert sm.start_order(['table_1'])[0]
    nav.complete_current(True)
    assert sm.handle_confirm('kitchen', True)[0]
    assert sm.state() == OrderStatus.STATE_GOING_TO_TABLE

    accepted, cancelled, _ = sm.handle_cancel([])
    assert accepted and cancelled == ['table_1']
    assert nav.sent_goals == ['kitchen', 'table_1', 'kitchen']
    nav.complete_current(True)
    assert nav.sent_goals == ['kitchen', 'table_1', 'kitchen', 'home']
    nav.complete_current(True)
    assert results[-1][0] is False
    assert results[-1][1] == OrderStatus.STATE_CANCELLED


def test_scenario_6_multi_table_all_confirmed():
    _, _, _, nav, sm, results = make_harness()
    assert sm.start_order(['table_1', 'table_2', 'table_3'])[0]
    nav.complete_current(True)
    assert sm.handle_confirm('kitchen', True)[0]

    for tbl in ['table_1', 'table_2', 'table_3']:
        nav.complete_current(True)
        assert sm.handle_confirm(tbl, True)[0]

    assert nav.sent_goals == ['kitchen', 'table_1', 'table_2', 'table_3', 'home']
    nav.complete_current(True)
    assert results[-1][0] is True
    assert results[-1][1] == OrderStatus.STATE_COMPLETED


def test_scenario_7_multi_table_partial_cancel_and_timeout():
    node, _, _, nav, sm, results = make_harness()
    assert sm.start_order(['table_1', 'table_2', 'table_3'])[0]
    nav.complete_current(True)
    assert sm.handle_confirm('kitchen', True)[0]
    assert sm.state() == OrderStatus.STATE_GOING_TO_TABLE

    # Cancel table_2 while heading to table_1
    ok, cancelled, _ = sm.handle_cancel(['table_2'])
    assert ok and cancelled == ['table_2']
    assert sm.state() == OrderStatus.STATE_GOING_TO_TABLE

    # Confirm table_1
    nav.complete_current(True)
    assert sm.handle_confirm('table_1', True)[0]
    # Next should skip table_2 and go directly to table_3
    assert nav.sent_goals == ['kitchen', 'table_1', 'table_3']

    # Timeout at table_3 -> must return via kitchen before home
    nav.complete_current(True)
    node.timers[-1].fire()
    assert nav.sent_goals == ['kitchen', 'table_1', 'table_3', 'kitchen']
    nav.complete_current(True)
    assert nav.sent_goals == ['kitchen', 'table_1', 'table_3', 'kitchen', 'home']
    nav.complete_current(True)
    assert results[-1][0] is True
    assert results[-1][1] == OrderStatus.STATE_COMPLETED
