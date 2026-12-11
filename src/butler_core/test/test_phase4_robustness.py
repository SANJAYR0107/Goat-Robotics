"""Phase 4 tests: Nav2 retry-once, safe fallback, out-of-state confirm rejection, tray status."""

import json
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from butler_interfaces.msg import OrderStatus

from butler_core.butler_engine import (
    ButlerEngine,
    ButlerState,
    CompleteOrderAction,
    NavigateAction,
)
from butler_core.confirmation_manager import ConfirmationManager
from butler_core.order_manager import OrderManager
from butler_core.state_machine import ButlerStateMachine


class _FakeLogger:
    def info(self, msg):
        del msg

    def warn(self, msg):
        del msg

    def error(self, msg):
        del msg


class _FakeClock:
    def now(self):
        return SimpleNamespace(to_msg=lambda: Time(sec=1, nanosec=0))


class _FakeNode:
    def __init__(self):
        self.timers = []

    def create_timer(self, period, cb, callback_group=None):
        del period, cb, callback_group
        t = SimpleNamespace(cancel=lambda: None)
        self.timers.append(t)
        return t

    def destroy_timer(self, timer):
        timer.cancel()

    def get_logger(self):
        return _FakeLogger()

    def get_clock(self):
        return _FakeClock()


class _FakeNav:
    def __init__(self):
        self.sent_goals = []
        self._pending = None

    def send_goal(self, loc, on_done):
        self.sent_goals.append(loc)
        self._pending = (loc, on_done)
        return True

    def cancel_active_goal(self):
        self._pending = None
        return True

    def complete(self, success):
        loc, cb = self._pending
        self._pending = None
        st = GoalStatus.STATUS_SUCCEEDED if success else GoalStatus.STATUS_ABORTED
        cb(success, st, f'done:{loc}')


def _last_nav(actions):
    navs = [a for a in actions if isinstance(a, NavigateAction)]
    return navs[-1] if navs else None


def test_nav_abort_retries_once_and_recovers():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'], max_nav_retries=1)
    _, _, actions = eng.start_order(['table_1'])
    nav1 = _last_nav(actions)
    assert nav1.location == 'kitchen'

    # First abort at kitchen -> retry once
    retry_actions = eng.on_nav_result(nav1.nav_seq, 'kitchen', False, 'ABORTED')
    assert eng.state() == ButlerState.GOING_TO_KITCHEN
    nav_retry = _last_nav(retry_actions)
    assert nav_retry.location == 'kitchen' and nav_retry.nav_seq != nav1.nav_seq

    # Retry succeeds -> WAITING_KITCHEN_CONFIRM
    eng.on_nav_result(nav_retry.nav_seq, 'kitchen', True, 'OK')
    assert eng.state() == ButlerState.WAITING_KITCHEN_CONFIRM
    _, _, actions = eng.on_confirm('kitchen', True)

    # First abort at table_1 -> retry once, then succeed
    nav_t1 = _last_nav(actions)
    retry_t1 = eng.on_nav_result(nav_t1.nav_seq, 'table_1', False, 'ABORTED')
    assert eng.state() == ButlerState.GOING_TO_TABLE
    nav_t1_retry = _last_nav(retry_t1)
    assert nav_t1_retry.location == 'table_1'
    eng.on_nav_result(nav_t1_retry.nav_seq, 'table_1', True, 'OK')
    assert eng.state() == ButlerState.WAITING_TABLE_CONFIRM

    _, _, actions = eng.on_confirm('table_1', True)
    nav_home = _last_nav(actions)
    assert nav_home.location == 'home'
    actions = eng.on_nav_result(nav_home.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is True and comp.final_state == ButlerState.COMPLETED


def test_nav_abort_after_retry_falls_back_by_tray_rule():
    # Case 1: kitchen fails twice -> direct home (tray empty)
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'], max_nav_retries=1)
    _, _, actions = eng.start_order(['table_1'])
    n1 = _last_nav(actions)
    n2 = _last_nav(eng.on_nav_result(n1.nav_seq, 'kitchen', False, 'ABORT1'))
    assert n2.location == 'kitchen'
    fallback = eng.on_nav_result(n2.nav_seq, 'kitchen', False, 'ABORT2')
    assert eng.tray() == frozenset()
    n_home = _last_nav(fallback)
    assert n_home.location == 'home'
    done = eng.on_nav_result(n_home.nav_seq, 'home', True, 'OK')
    assert [a for a in done if isinstance(a, CompleteOrderAction)][0].final_state == (
        ButlerState.FAILED
    )

    # Case 2: table_1 fails twice with [table_1, table_2] -> keeps table_1 on tray,
    # tries table_2, then returns to kitchen before home
    eng2 = ButlerEngine(['table_1', 'table_2', 'table_3'], max_nav_retries=1)
    _, _, actions = eng2.start_order(['table_1', 'table_2'])
    eng2.on_nav_result(_last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng2.on_confirm('kitchen', True)

    nt1_a = _last_nav(actions)
    nt1_b = _last_nav(eng2.on_nav_result(nt1_a.nav_seq, 'table_1', False, 'ABORT1'))
    after_t1 = eng2.on_nav_result(nt1_b.nav_seq, 'table_1', False, 'ABORT2')
    assert 'table_1' in eng2.tray()
    nt2 = _last_nav(after_t1)
    assert nt2.location == 'table_2'

    eng2.on_nav_result(nt2.nav_seq, 'table_2', True, 'OK')
    _, _, actions = eng2.on_confirm('table_2', True)
    assert eng2.tray() == frozenset({'table_1'})
    n_ret_k = _last_nav(actions)
    assert n_ret_k.location == 'kitchen'

    # Returning to kitchen fails twice -> never stuck, falls back to home
    n_ret_k2 = _last_nav(eng2.on_nav_result(n_ret_k.nav_seq, 'kitchen', False, 'K_ERR1'))
    assert n_ret_k2.location == 'kitchen'
    after_k_fail = eng2.on_nav_result(n_ret_k2.nav_seq, 'kitchen', False, 'K_ERR2')
    n_home2 = _last_nav(after_k_fail)
    assert n_home2.location == 'home'
    done2 = eng2.on_nav_result(n_home2.nav_seq, 'home', True, 'OK')
    assert [a for a in done2 if isinstance(a, CompleteOrderAction)][0].final_state == (
        ButlerState.FAILED
    )


def test_confirmations_ignored_outside_waiting_or_wrong_location():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    assert eng.on_confirm('kitchen', True)[0] is False

    _, _, actions = eng.start_order(['table_1'])
    assert eng.state() == ButlerState.GOING_TO_KITCHEN
    assert eng.on_confirm('kitchen', True)[0] is False

    eng.on_nav_result(_last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    assert eng.on_confirm('table_1', True)[0] is False
    ok, _, actions = eng.on_confirm('kitchen', True)
    assert ok

    assert eng.state() == ButlerState.GOING_TO_TABLE
    assert eng.on_confirm('table_1', True)[0] is False

    eng.on_nav_result(_last_nav(actions).nav_seq, 'table_1', True, 'OK')
    assert eng.on_confirm('table_2', True)[0] is False
    ok, _, actions = eng.on_confirm('table_1', True)
    assert ok

    assert eng.state() == ButlerState.RETURNING_HOME
    assert eng.on_confirm('table_1', True)[0] is False


def test_tray_status_json_includes_state_target_and_tray():
    node = _FakeNode()
    om = OrderManager(['table_1', 'table_2', 'table_3'])
    cm = ConfirmationManager(node)
    nav = _FakeNav()
    sm = ButlerStateMachine(node=node, order_manager=om, confirmation_manager=cm, nav_client=nav)
    try:
        idle_payload = json.loads(sm.build_tray_status_json())
        assert idle_payload['state'] == OrderStatus.STATE_IDLE
        assert idle_payload['tray'] == []

        assert sm.handle_add_order('table_1', 'ord_a')[0]
        assert sm.handle_add_order('table_2', 'ord_b')[0]
        nav.complete(True)
        assert sm.handle_confirm('kitchen', True)[0]

        moving_payload = json.loads(sm.build_tray_status_json())
        assert moving_payload['state_name'] == 'GOING_TO_TABLE'
        assert moving_payload['current_target'] == 'table_1'
        assert moving_payload['tray'] == ['table_1', 'table_2']
        assert moving_payload['tray_order_ids'] == ['ord_a', 'ord_b']
        assert moving_payload['carrying_food'] is True
    finally:
        sm.shutdown()
