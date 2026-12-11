"""Unit tests for Phase 2 order batching, queueing, validation, and auto next-trip start."""

from butler_interfaces.msg import OrderStatus

from butler_core.butler_engine import ButlerEngine, ButlerState, NavigateAction
from test_state_machine import make_harness


def _last_nav(actions):
    navs = [a for a in actions if isinstance(a, NavigateAction)]
    return navs[-1] if navs else None


def test_add_order_idle_auto_and_explicit_ids():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    ok, oid1, msg, actions = eng.add_order('table_1', '')
    assert ok and oid1 == 'order_1' and 'started' in msg.lower()
    assert _last_nav(actions).location == 'kitchen'

    # Second order before kitchen pickup with explicit order_id joins current batch
    ok2, oid2, msg2, actions2 = eng.add_order('table_2', 'vip-22')
    assert ok2 and oid2 == 'vip-22' and 'current batch' in msg2.lower()
    assert actions2 == []
    snap = eng.snapshot()
    assert snap.ordered_tables == ['table_1', 'table_2']
    assert snap.pending_tables == ['table_1', 'table_2']


def test_kitchen_pickup_is_exact_batch_cutoff():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    _, _, _, actions = eng.add_order('table_1', 'o1')
    eng.on_nav_result(_last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    assert eng.state() == ButlerState.WAITING_KITCHEN_CONFIRM

    # Arriving in WAITING_KITCHEN_CONFIRM (before confirm) still joins current batch
    ok2, _, _, _ = eng.add_order('table_2', 'o2')
    assert ok2
    assert eng.snapshot().pending_tables == ['table_1', 'table_2']

    # Kitchen pickup confirmation cuts off current batch and loads both onto tray
    ok_k, _, actions = eng.on_confirm('kitchen', True)
    assert ok_k
    assert eng.tray() == frozenset({'table_1', 'table_2'})

    # Arriving after pickup enters next-trip queue
    ok3, oid3, msg3, actions3 = eng.add_order('table_3', 'o3')
    assert ok3 and oid3 == 'o3' and 'queued for next trip' in msg3.lower()
    assert actions3 == []
    assert [q.table_id for q in eng.queued_orders()] == ['table_3']
    assert eng.tray() == frozenset({'table_1', 'table_2'})


def test_validation_rejects_invalid_duplicate_order_id_and_active_table():
    eng = ButlerEngine(['table_1', 'table_2', 'table_3'])
    ok, oid, msg, _ = eng.add_order('table_99', '')
    assert not ok and oid == '' and 'Unknown table_id' in msg

    ok1, _, _, actions = eng.add_order('table_1', 'dup-id')
    assert ok1
    # Duplicate active table
    ok_dup_tbl, _, msg_tbl, _ = eng.add_order('table_1', 'other-id')
    assert not ok_dup_tbl and 'already has an active' in msg_tbl

    # Duplicate order_id
    ok_dup_oid, _, msg_oid, _ = eng.add_order('table_2', 'dup-id')
    assert not ok_dup_oid and 'Duplicate order_id' in msg_oid

    # Move past kitchen pickup and reach table_1 (waiting at table_1)
    eng.on_nav_result(_last_nav(actions).nav_seq, 'kitchen', True, 'OK')
    _, _, actions = eng.on_confirm('kitchen', True)
    eng.on_nav_result(_last_nav(actions).nav_seq, 'table_1', True, 'OK')
    # Still waiting at table_1 -> active undelivered, so reject
    ok_wait, _, msg_wait, _ = eng.add_order('table_1', 'fresh-id')
    assert not ok_wait and 'already has an active' in msg_wait

    # Once table_1 is delivered, table_1 can be queued for next trip
    eng.on_confirm('table_1', True)
    ok_requeue, _, msg_rq, _ = eng.add_order('table_1', 'fresh-id')
    assert ok_requeue and 'queued for next trip' in msg_rq.lower()

    # Duplicate queued table is rejected
    ok_qdup, _, msg_qdup, _ = eng.add_order('table_1', 'another-id')
    assert not ok_qdup and 'already has an active' in msg_qdup


def test_auto_start_next_queued_batch_when_trip_ends():
    _, om, _, nav, sm, results = make_harness()

    # Start Trip 1 via backward-compatible DeliverOrder start_order
    assert sm.start_order(['table_1'])[0]
    assert nav.sent_goals == ['kitchen']

    # Add table_2 before kitchen confirmation -> joins Trip 1 batch
    ok2, oid2, _ = sm.handle_add_order('table_2', 'batch-t2')
    assert ok2 and oid2 == 'batch-t2'

    # Arrive & confirm kitchen -> tray has both table_1 and table_2
    nav.complete_current(True)
    assert sm.handle_confirm('kitchen', True)[0]
    assert om.snapshot().tray == frozenset({'table_1', 'table_2'})

    # Add table_3 after pickup -> queued for Trip 2
    ok3, oid3, _ = sm.handle_add_order('table_3', 'next-t3')
    assert ok3 and oid3 == 'next-t3'

    # Deliver table_1 and table_2
    nav.complete_current(True)
    assert sm.handle_confirm('table_1', True)[0]
    nav.complete_current(True)
    assert sm.handle_confirm('table_2', True)[0]

    # Return home for Trip 1 -> completes Trip 1 AND auto-starts Trip 2 (kitchen for table_3)
    nav.complete_current(True)
    assert len(results) == 1
    assert results[0][0] is True and results[0][1] == OrderStatus.STATE_COMPLETED
    assert sm.state() == OrderStatus.STATE_GOING_TO_KITCHEN
    assert nav.sent_goals == ['kitchen', 'table_1', 'table_2', 'home', 'kitchen']

    # Finish Trip 2 for table_3
    nav.complete_current(True)
    assert sm.handle_confirm('kitchen', True)[0]
    assert om.snapshot().tray == frozenset({'table_3'})
    nav.complete_current(True)
    assert sm.handle_confirm('table_3', True)[0]
    nav.complete_current(True)
    assert sm.state() == OrderStatus.STATE_IDLE
    assert nav.sent_goals == [
        'kitchen', 'table_1', 'table_2', 'home', 'kitchen', 'table_3', 'home'
    ]
