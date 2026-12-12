"""ROS 2 state machine adapter delegating generic tray decisions to ButlerEngine."""

import json
import queue
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

from butler_interfaces.msg import OrderStatus

from butler_core.butler_engine import (
    ButlerEngine,
    CancelNavigationAction,
    CancelTimerAction,
    CompleteOrderAction,
    NavigateAction,
    STATE_NAMES,
    StartTimerAction,
)
from butler_core.confirmation_manager import ConfirmationManager
from butler_core.order_manager import OrderManager


class ButlerStateMachine:
    """Thread-safe ROS adapter feeding events into ButlerEngine and executing its actions."""

    def __init__(
        self,
        node,
        order_manager: OrderManager,
        confirmation_manager: ConfirmationManager,
        nav_client,
        default_confirm_timeout_sec: float = 15.0,
        on_status_change: Optional[Callable[[OrderStatus], None]] = None,
        on_order_complete: Optional[Callable[[bool, int, str], None]] = None,
        kitchen_timeout_sec: Optional[float] = None,
        table_timeout_sec: Optional[float] = None,
        table_order_policy: str = 'shortest',
        location_coords: Optional[Dict[str, Tuple[float, float]]] = None,
        max_nav_retries: int = 1,
        confirm_mode: str = 'manual',
        readiness_provider: Optional[Callable[[], Tuple[bool, List[str]]]] = None,
    ):
        self._node = node
        self._orders = order_manager
        self._confirm = confirmation_manager
        self._nav = nav_client
        self._on_status_change = on_status_change
        self._on_order_complete = on_order_complete
        self._readiness_provider = readiness_provider
        self._lock = threading.RLock()

        coords = location_coords
        if coords is None and hasattr(nav_client, 'location_coords'):
            coords = nav_client.location_coords()

        self._engine = ButlerEngine(
            valid_tables=order_manager.valid_tables(),
            default_confirm_timeout_sec=default_confirm_timeout_sec,
            clock_fn=self._now_sec,
            kitchen_timeout_sec=kitchen_timeout_sec,
            table_timeout_sec=table_timeout_sec,
            table_order_policy=table_order_policy,
            location_coords=coords,
            max_nav_retries=max_nav_retries,
            confirm_mode=confirm_mode,
        )

        self._event_queue: queue.SimpleQueue = queue.SimpleQueue()
        self._shutting_down = False
        self._stop_requested = False
        self._worker_ident: Optional[int] = None
        self._in_nav_cb = False
        self._worker = threading.Thread(
            target=self._event_loop,
            name='butler_event_worker',
            daemon=True,
        )
        if hasattr(nav_client, 'set_event_submitter'):
            nav_client.set_event_submitter(self._submit_nav_callback)
        if hasattr(nav_client, 'set_cancel_error_callback'):
            nav_client.set_cancel_error_callback(self._on_cancel_failed)
        self._worker.start()

    def shutdown(self) -> None:
        if self._shutting_down:
            return
        self._shutting_down = True
        if hasattr(self._confirm, 'shutdown'):
            self._confirm.shutdown()
        else:
            self._confirm.cancel_wait()
        if hasattr(self._nav, 'shutdown'):
            self._nav.shutdown()
        done = threading.Event()
        self._event_queue.put(('__stop__', None, done, []))
        if threading.get_ident() != self._worker_ident:
            done.wait(timeout=2.0)
            self._worker.join(timeout=2.0)

    def _now_sec(self) -> float:
        try:
            ns = self._node.get_clock().now().nanoseconds
            if ns > 0:
                return ns / 1e9
        except Exception:
            pass
        return time.monotonic()

    def is_idle(self) -> bool:
        with self._lock:
            return self._engine.is_idle()

    def state(self) -> int:
        with self._lock:
            return self._engine.state()

    def transitions(self) -> List[str]:
        with self._lock:
            return self._engine.transitions()

    def start_order(
        self,
        table_ids: List[str],
        timeout_override_sec: float = 0.0,
        confirm_mode: Optional[str] = None,
        table_order_policy: Optional[str] = None,
    ) -> Tuple[bool, str]:
        return self._submit_event(
            'start_order',
            (list(table_ids), float(timeout_override_sec), confirm_mode, table_order_policy),
        )

    def update_runtime_config(
        self,
        confirm_mode: Optional[str] = None,
        confirm_timeout_sec: Optional[float] = None,
        kitchen_timeout_sec: Optional[float] = None,
        table_timeout_sec: Optional[float] = None,
        table_order_policy: Optional[str] = None,
        max_nav_retries: Optional[int] = None,
    ) -> None:
        self._submit_event(
            'update_config',
            {
                'confirm_mode': confirm_mode,
                'confirm_timeout_sec': confirm_timeout_sec,
                'kitchen_timeout_sec': kitchen_timeout_sec,
                'table_timeout_sec': table_timeout_sec,
                'table_order_policy': table_order_policy,
                'max_nav_retries': max_nav_retries,
            },
        )

    def handle_confirm(self, location: str, accept: bool) -> Tuple[bool, str]:
        return self._submit_event('confirm', (location, bool(accept)))

    def handle_cancel(self, table_ids: List[str]) -> Tuple[bool, List[str], str]:
        return self._submit_event('cancel', list(table_ids))

    def handle_add_order(
        self, table_id: str, order_id: str = ''
    ) -> Tuple[bool, str, str]:
        return self._submit_event('add_order', (table_id, order_id))

    def set_readiness_provider(
        self, provider: Optional[Callable[[], Tuple[bool, List[str]]]]
    ) -> None:
        self._readiness_provider = provider

    def _readiness_status(self) -> Tuple[bool, List[str]]:
        if self._readiness_provider is None:
            return True, []
        return self._readiness_provider()

    def build_status_msg(self) -> OrderStatus:
        with self._lock:
            return self._build_status_msg_locked()

    def build_tray_status_json(self) -> str:
        with self._lock:
            return self._build_tray_status_json_locked()

    def build_status_and_tray_json(self) -> Tuple[OrderStatus, str]:
        with self._lock:
            return self._build_status_msg_locked(), self._build_tray_status_json_locked()

    def _build_tray_status_json_locked(self) -> str:
        snap = self._engine.snapshot()
        ready, reasons = self._readiness_status()
        detail = snap.detail
        if snap.state == OrderStatus.STATE_IDLE and not ready:
            detail = f'Waiting for Gazebo/Nav2 readiness: {"; ".join(reasons)}'
        payload = {
            'state': snap.state,
            'state_name': snap.state_name,
            'current_target': snap.current_target,
            'tray': sorted(snap.tray),
            'tray_order_ids': sorted(snap.tray_order_ids),
            'carrying_food': snap.carrying_food,
            'confirm_mode': snap.confirm_mode,
            'queued_tables': snap.queued_tables,
            'nav_ready': bool(ready),
            'nav_not_ready_reasons': list(reasons),
            'detail': detail,
        }
        return json.dumps(payload, sort_keys=True)

    def _build_status_msg_locked(self) -> OrderStatus:
        snap = self._engine.snapshot()
        ready, reasons = self._readiness_status()
        detail = snap.detail
        if snap.state == OrderStatus.STATE_IDLE and not ready:
            detail = f'Waiting for Gazebo/Nav2 readiness: {"; ".join(reasons)}'
        msg = OrderStatus()
        try:
            msg.stamp = self._node.get_clock().now().to_msg()
        except Exception:
            pass
        msg.state = snap.state
        msg.state_name = snap.state_name
        msg.current_target = snap.current_target
        msg.ordered_tables = snap.ordered_tables
        msg.pending_tables = snap.pending_tables
        msg.delivered_tables = snap.delivered_tables
        msg.cancelled_tables = snap.cancelled_tables
        msg.timed_out_tables = snap.timed_out_tables
        msg.carrying_food = snap.carrying_food
        msg.remaining_wait_sec = snap.remaining_wait_sec
        msg.detail = detail
        return msg

    def _sync_locked(self, prev_transitions_len: int) -> Optional[OrderStatus]:
        if self._shutting_down or self._stop_requested:
            return None
        snap = self._engine.snapshot()
        self._orders.sync_from_engine(snap)
        transitions = self._engine.transitions()
        for idx in range(prev_transitions_len, len(transitions)):
            st_name = transitions[idx]
            if st_name == 'IDLE':
                continue
            try:
                self._node.get_logger().info(
                    f'[STATE -> {st_name}] target={snap.current_target} | {snap.detail}'
                )
            except Exception:
                pass
        if prev_transitions_len == len(transitions) and 'retrying' in snap.detail:
            try:
                self._node.get_logger().warn(
                    f'[RETRY] target={snap.current_target} | {snap.detail}'
                )
            except Exception:
                pass
        if not self._shutting_down and self._on_status_change is not None:
            return self._build_status_msg_locked()
        return None

    def _execute_actions(self, actions: List[object]) -> None:
        for act in actions:
            if self._shutting_down or self._stop_requested:
                return
            if isinstance(act, CancelTimerAction):
                self._confirm.cancel_wait()
            elif isinstance(act, CancelNavigationAction):
                self._nav.cancel_active_goal()
            elif isinstance(act, StartTimerAction):
                wait_seq = act.wait_seq
                self._confirm.begin_wait(
                    act.location,
                    act.timeout_sec,
                    lambda loc: self.handle_confirm(loc, True),
                    lambda loc, ws=wait_seq: self._on_confirm_timeout(loc, ws),
                    lambda loc: self.handle_confirm(loc, False),
                )
            elif isinstance(act, NavigateAction):
                self._nav.send_goal(
                    act.location,
                    lambda ok, code, msg, s=act.nav_seq, loc=act.location: self._on_nav_done(
                        s, loc, ok, code, msg
                    ),
                )
            elif isinstance(act, CompleteOrderAction):
                self._finish_order(
                    act.success,
                    act.final_state,
                    act.summary,
                    act.can_start_next,
                    act.reset_to_idle,
                )

    def _submit_nav_callback(self, fn: Callable[[], None]) -> None:
        self._submit_event('nav_cb', fn)

    def _on_cancel_failed(self, reason: str) -> None:
        if threading.get_ident() == self._worker_ident:
            _, actions = self._process_event('cancel_failed', (reason,))
            if actions:
                self._execute_actions(actions)
            return
        self._submit_event('cancel_failed', (reason,))

    def _submit_event(self, kind: str, payload, wait: bool = True):
        if self._shutting_down or self._stop_requested:
            raise RuntimeError('ButlerStateMachine has been shut down.')
        if not wait or threading.get_ident() == self._worker_ident:
            self._event_queue.put((kind, payload, None, None))
            return None
        done = threading.Event()
        result_box: List[object] = []
        self._event_queue.put((kind, payload, done, result_box))
        done.wait()
        if result_box and isinstance(result_box[0], Exception):
            raise result_box[0]
        return result_box[0] if result_box else None

    def _event_loop(self) -> None:
        self._worker_ident = threading.get_ident()
        while not self._stop_requested:
            kind, payload, done_event, result_box = self._event_queue.get()
            if kind == '__stop__':
                self._stop_requested = True
                if done_event is not None:
                    done_event.set()
                break
            if self._shutting_down:
                if done_event is not None:
                    done_event.set()
                continue
            try:
                if kind == 'nav_cb':
                    self._in_nav_cb = True
                    try:
                        payload()
                    finally:
                        self._in_nav_cb = False
                    res = None
                else:
                    res, actions = self._process_event(kind, payload)
                    if actions and not self._shutting_down:
                        self._execute_actions(actions)
                if result_box is not None:
                    result_box.append(res)
            except Exception as exc:
                if not self._shutting_down:
                    try:
                        self._node.get_logger().error(f'Event error ({kind}): {exc}')
                    except Exception:
                        pass
                if result_box is not None:
                    result_box.append(exc)
            finally:
                if done_event is not None:
                    done_event.set()

    def _process_event(self, kind: str, payload) -> Tuple[object, List[object]]:
        emit_msg: Optional[OrderStatus] = None
        ret_val: object = None
        ret_actions: List[object] = []

        with self._lock:
            prev_len = len(self._engine.transitions())
            if kind == 'start_order':
                ready, reasons = self._readiness_status()
                if not ready:
                    msg = f'Simulation/Nav2 not ready yet ({"; ".join(reasons)}).'
                    return (False, msg), []
                table_ids, timeout_override, confirm_mode, table_order_policy = payload
                ok, msg, actions = self._engine.start_order(
                    table_ids,
                    timeout_override,
                    confirm_mode=confirm_mode,
                    table_order_policy=table_order_policy,
                )
                if ok:
                    emit_msg = self._sync_locked(prev_len)
                ret_val, ret_actions = (ok, msg), (actions if ok else [])

            elif kind == 'update_config':
                self._engine.update_config(**payload)
                if self._engine.is_idle():
                    emit_msg = self._sync_locked(prev_len)

            elif kind == 'add_order':
                table_id, order_id = payload
                accepted, resolved_oid, msg, actions = self._engine.add_order(
                    table_id, order_id
                )
                if accepted:
                    emit_msg = self._sync_locked(prev_len)
                ret_val = (accepted, resolved_oid, msg)
                ret_actions = actions if accepted else []

            elif kind == 'confirm':
                location, accept = payload
                accepted, message, actions = self._engine.on_confirm(location, accept)
                if accepted:
                    emit_msg = self._sync_locked(prev_len)
                ret_val = (accepted, message)
                ret_actions = actions if accepted else []

            elif kind == 'cancel':
                table_ids = payload
                accepted, cancelled, msg, actions = self._engine.on_cancel(table_ids)
                if accepted:
                    emit_msg = self._sync_locked(prev_len)
                ret_val = (accepted, cancelled, msg)
                ret_actions = actions if accepted else []

            elif kind == 'nav_result':
                nav_seq, location, success, message = payload
                actions = self._engine.on_nav_result(nav_seq, location, success, message)
                if actions:
                    emit_msg = self._sync_locked(prev_len)
                ret_actions = actions

            elif kind == 'timeout':
                location, wait_seq = payload
                actions = self._engine.on_timeout(location, wait_seq)
                if actions:
                    emit_msg = self._sync_locked(prev_len)
                ret_actions = actions

            elif kind == 'cancel_failed':
                (reason,) = payload
                actions = self._engine.on_cancel_failed(reason)
                if actions:
                    emit_msg = self._sync_locked(prev_len)
                ret_actions = actions

        if emit_msg is not None and not self._shutting_down and self._on_status_change is not None:
            self._on_status_change(emit_msg)

        return ret_val, ret_actions

    def _on_nav_done(
        self, nav_seq: int, location: str, success: bool, status_code: int, message: str
    ) -> None:
        del status_code
        if self._shutting_down or self._stop_requested:
            return
        if self._in_nav_cb and threading.get_ident() == self._worker_ident:
            _, actions = self._process_event(
                'nav_result', (nav_seq, location, success, message)
            )
            if actions and not self._shutting_down:
                self._execute_actions(actions)
            return
        try:
            self._submit_event('nav_result', (nav_seq, location, success, message))
        except RuntimeError:
            return

    def _on_confirm_timeout(self, location: str, wait_seq: Optional[int] = None) -> None:
        if self._shutting_down or self._stop_requested:
            return
        try:
            self._submit_event('timeout', (location, wait_seq))
        except RuntimeError:
            return

    def _finish_order(
        self,
        success: bool,
        final_state: int,
        summary: str,
        can_start_next: bool = True,
        reset_to_idle: bool = True,
    ) -> None:
        if self._shutting_down or self._stop_requested:
            return
        if self._on_order_complete is not None:
            self._on_order_complete(success, final_state, summary)
        next_actions: List[object] = []
        emit_msg: Optional[OrderStatus] = None
        with self._lock:
            if self._shutting_down or self._stop_requested:
                return
            if not reset_to_idle:
                self._orders.sync_from_engine(self._engine.snapshot())
                if self._on_status_change is not None and not self._shutting_down:
                    emit_msg = self._build_status_msg_locked()
            else:
                self._engine.reset_to_idle()
                self._orders.reset()
                if can_start_next:
                    next_actions = self._engine.start_queued_batch()
                if next_actions:
                    emit_msg = self._sync_locked(0)
                elif self._on_status_change is not None and not self._shutting_down:
                    emit_msg = self._build_status_msg_locked()
        if emit_msg is not None and not self._shutting_down and self._on_status_change is not None:
            self._on_status_change(emit_msg)
        if next_actions and not self._shutting_down and reset_to_idle:
            self._execute_actions(next_actions)


__all__ = ['ButlerStateMachine', 'STATE_NAMES']
