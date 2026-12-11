"""Pure-Python unit tests for ButlerEngine (zero ROS imports, injected fake clock)."""

import ast
from pathlib import Path

from butler_core.butler_engine import (
    ButlerEngine,
    ButlerState,
    CancelNavigationAction,
    CancelTimerAction,
    CompleteOrderAction,
    NavigateAction,
    StartTimerAction,
)


class InjectedClock:
    def __init__(self, start: float = 100.0):
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def last_nav(actions):
    navs = [a for a in actions if isinstance(a, NavigateAction)]
    return navs[-1] if navs else None


def test_butler_engine_has_zero_ros_imports():
    src_path = (
        Path(__file__).resolve().parent.parent / 'butler_core' / 'butler_engine.py'
    )
    tree = ast.parse(src_path.read_text(encoding='utf-8'))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported.add(alias.name.split('.')[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module.split('.')[0])
    forbidden = {'rclpy', 'butler_interfaces', 'nav2_msgs', 'geometry_msgs', 'action_msgs'}
    assert not (imported & forbidden), f'Forbidden ROS imports found: {imported & forbidden}'


def test_engine_scenario_1_single_table_and_injected_clock():
    clk = InjectedClock(10.0)
    eng = ButlerEngine(
        ['table_1', 'table_2', 'table_3'], default_confirm_timeout_sec=8.0, clock_fn=clk
    )
    ok, _, actions = eng.start_order(['table_1'])
    assert ok
    nav = last_nav(actions)
    assert nav.location == 'kitchen'
    assert eng.tray() == frozenset()

    actions = eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    assert any(isinstance(a, StartTimerAction) and a.timeout_sec == 8.0 for a in actions)
    clk.advance(3.5)
    assert eng.snapshot().remaining_wait_sec == 4.5

    ok, _, actions = eng.on_confirm('kitchen', True)
    assert ok and any(isinstance(a, CancelTimerAction) for a in actions)
    assert eng.tray() == frozenset({'table_1'})
    assert eng.snapshot().carrying_food is True

    nav = last_nav(actions)
    assert nav.location == 'table_1'
    actions = eng.on_nav_result(nav.nav_seq, 'table_1', True, 'OK')
    assert eng.state() == ButlerState.WAITING_TABLE_CONFIRM

    ok, _, actions = eng.on_confirm('table_1', True)
    assert ok
    assert eng.tray() == frozenset()
    assert eng.snapshot().carrying_food is False
    nav = last_nav(actions)
    assert nav.location == 'home'

    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)]
    assert len(comp) == 1 and comp[0].success is True
    assert comp[0].final_state == ButlerState.COMPLETED


def test_engine_scenario_2_kitchen_timeout():
    clk = InjectedClock(0.0)
    eng = ButlerEngine(
        ['table_1', 'table_2', 'table_3'], default_confirm_timeout_sec=5.0, clock_fn=clk
    )
    _, _, actions = eng.start_order(['table_1'])
    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')

    clk.advance(5.0)
    actions = eng.on_timeout('kitchen')
    assert eng.tray() == frozenset()
    nav = last_nav(actions)
    assert nav.location == 'home'

    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is False and comp.final_state == ButlerState.FAILED


def test_engine_scenario_3_table_timeout_tray_stays_non_empty():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'], default_confirm_timeout_sec=5.0)
    _, _, actions = eng.start_order(['table_2'])
    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng.on_confirm('kitchen', True)
    assert eng.tray() == frozenset({'table_2'})

    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'table_2', True, 'OK')
    actions = eng.on_timeout('table_2')
    assert eng.tray() == frozenset({'table_2'})
    nav = last_nav(actions)
    assert nav.location == 'kitchen'

    actions = eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    assert eng.tray() == frozenset()
    nav = last_nav(actions)
    assert nav.location == 'home'

    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is False and comp.final_state == ButlerState.FAILED


def test_engine_scenario_4_cancel_before_pickup():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    _, _, _ = eng.start_order(['table_1'])
    ok, cancelled, _, actions = eng.on_cancel([])
    assert ok and cancelled == ['table_1']
    assert any(isinstance(a, CancelNavigationAction) for a in actions)
    assert eng.tray() == frozenset()
    nav = last_nav(actions)
    assert nav.location == 'home'

    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is False and comp.final_state == ButlerState.CANCELLED


def test_engine_scenario_5_cancel_after_pickup():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    _, _, actions = eng.start_order(['table_1'])
    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    eng.on_confirm('kitchen', True)
    assert eng.tray() == frozenset({'table_1'})

    ok, cancelled, _, actions = eng.on_cancel([])
    assert ok and cancelled == ['table_1']
    assert eng.tray() == frozenset({'table_1'})
    assert any(isinstance(a, CancelNavigationAction) for a in actions)
    nav = last_nav(actions)
    assert nav.location == 'kitchen'

    actions = eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    assert eng.tray() == frozenset()
    nav = last_nav(actions)
    assert nav.location == 'home'
    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is False and comp.final_state == ButlerState.CANCELLED


def test_engine_scenario_6_multi_table_all_confirmed():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    _, _, actions = eng.start_order(['table_1', 'table_2', 'table_3'])
    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng.on_confirm('kitchen', True)
    assert eng.tray() == frozenset({'table_1', 'table_2', 'table_3'})

    for idx, tbl in enumerate(['table_1', 'table_2', 'table_3']):
        nav = last_nav(actions)
        assert nav.location == tbl
        eng.on_nav_result(nav.nav_seq, tbl, True, 'OK')
        _, _, actions = eng.on_confirm(tbl, True)
        expected_remaining = {'table_1', 'table_2', 'table_3'} - set(
            ['table_1', 'table_2', 'table_3'][: idx + 1]
        )
        assert eng.tray() == frozenset(expected_remaining)

    nav = last_nav(actions)
    assert nav.location == 'home'
    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is True and comp.final_state == ButlerState.COMPLETED


def test_engine_scenario_7_partial_cancel_and_timeout_tray_invariant():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    _, _, actions = eng.start_order(['table_1', 'table_2', 'table_3'])
    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng.on_confirm('kitchen', True)
    assert eng.tray() == frozenset({'table_1', 'table_2', 'table_3'})

    # Cancel table_2 mid-route: stays on tray
    ok, cancelled, _, cancel_actions = eng.on_cancel(['table_2'])
    assert ok and cancelled == ['table_2'] and cancel_actions == []
    assert eng.tray() == frozenset({'table_1', 'table_2', 'table_3'})

    # Deliver table_1 -> removes only table_1 from tray
    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'table_1', True, 'OK')
    _, _, actions = eng.on_confirm('table_1', True)
    assert eng.tray() == frozenset({'table_2', 'table_3'})

    # Skips table_2 and visits table_3; timeout at table_3 -> stays on tray
    nav = last_nav(actions)
    assert nav.location == 'table_3'
    eng.on_nav_result(nav.nav_seq, 'table_3', True, 'OK')
    actions = eng.on_timeout('table_3')
    assert eng.tray() == frozenset({'table_2', 'table_3'})

    nav = last_nav(actions)
    assert nav.location == 'kitchen'
    actions = eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    assert eng.tray() == frozenset()
    nav = last_nav(actions)
    assert nav.location == 'home'
    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is True and comp.final_state == ButlerState.COMPLETED


def test_engine_partial_cancel_before_pickup_never_loads_cancelled_table():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    _, _, actions = eng.start_order(['table_1', 'table_2'])
    ok, cancelled, _, _ = eng.on_cancel(['table_1'])
    assert ok and cancelled == ['table_1']
    nav = last_nav(actions)
    eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng.on_confirm('kitchen', True)
    assert eng.tray() == frozenset({'table_2'})
    nav = last_nav(actions)
    assert nav.location == 'table_2'
    eng.on_nav_result(nav.nav_seq, 'table_2', True, 'OK')
    _, _, actions = eng.on_confirm('table_2', True)
    assert eng.tray() == frozenset()
    assert last_nav(actions).location == 'home'


def test_engine_confirm_mode_auto_requires_zero_confirmations():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'], confirm_mode='auto')
    ok, _, actions = eng.start_order(['table_1', 'table_3'])
    assert ok
    nav = last_nav(actions)
    assert nav.location == 'kitchen'

    actions = eng.on_nav_result(nav.nav_seq, 'kitchen', True, 'OK')
    assert eng.state() == ButlerState.GOING_TO_TABLE
    assert eng.tray() == frozenset({'table_1', 'table_3'})
    nav = last_nav(actions)
    assert nav.location == 'table_1'

    actions = eng.on_nav_result(nav.nav_seq, 'table_1', True, 'OK')
    assert eng.state() == ButlerState.GOING_TO_TABLE
    assert eng.tray() == frozenset({'table_3'})
    nav = last_nav(actions)
    assert nav.location == 'table_3'

    actions = eng.on_nav_result(nav.nav_seq, 'table_3', True, 'OK')
    assert eng.state() == ButlerState.RETURNING_HOME
    assert eng.tray() == frozenset()
    nav = last_nav(actions)
    assert nav.location == 'home'

    actions = eng.on_nav_result(nav.nav_seq, 'home', True, 'OK')
    comp = [a for a in actions if isinstance(a, CompleteOrderAction)][0]
    assert comp.success is True and comp.final_state == ButlerState.COMPLETED
    assert eng.snapshot().delivered_tables == ['table_1', 'table_3']


def test_engine_confirm_mode_table_only_and_kitchen_only():
    # table_only: auto pickup at kitchen, wait at table
    eng_t = ButlerEngine(['table_1', 'table_2', 'table_3'], confirm_mode='table_only')
    _, _, actions = eng_t.start_order(['table_1'])
    actions = eng_t.on_nav_result(last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    assert eng_t.state() == ButlerState.GOING_TO_TABLE
    assert eng_t.tray() == frozenset({'table_1'})
    actions = eng_t.on_nav_result(last_nav(actions).nav_seq, 'table_1', True, 'OK')
    assert eng_t.state() == ButlerState.WAITING_TABLE_CONFIRM
    actions = eng_t.on_timeout('table_1')
    assert eng_t.state() == ButlerState.RETURNING_TO_KITCHEN
    assert eng_t.tray() == frozenset({'table_1'})

    # kitchen_only: wait at kitchen, auto deliver at table
    eng_k = ButlerEngine(['table_1', 'table_2', 'table_3'], confirm_mode='kitchen_only')
    _, _, actions = eng_k.start_order(['table_2'])
    actions = eng_k.on_nav_result(last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    assert eng_k.state() == ButlerState.WAITING_KITCHEN_CONFIRM
    _, _, actions = eng_k.on_confirm('kitchen', True)
    assert last_nav(actions).location == 'table_2'
    actions = eng_k.on_nav_result(last_nav(actions).nav_seq, 'table_2', True, 'OK')
    assert eng_k.state() == ButlerState.RETURNING_HOME
    assert eng_k.tray() == frozenset()
