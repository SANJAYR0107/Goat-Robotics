"""Pure-Python butler decision engine with zero ROS imports and injected time."""

from dataclasses import dataclass, field
from enum import IntEnum
import itertools
import math
import time
from typing import Callable, Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple


class ButlerState(IntEnum):
    """Numeric state IDs aligned with butler_interfaces/msg/OrderStatus."""

    IDLE = 0
    GOING_TO_KITCHEN = 1
    WAITING_KITCHEN_CONFIRM = 2
    GOING_TO_TABLE = 3
    WAITING_TABLE_CONFIRM = 4
    RETURNING_TO_KITCHEN = 5
    RETURNING_HOME = 6
    COMPLETED = 7
    CANCELLED = 8
    FAILED = 9


STATE_NAMES = {s: s.name for s in ButlerState}
VALID_CONFIRM_MODES = ('manual', 'auto', 'kitchen_only', 'table_only')


def validate_confirm_mode(mode: str) -> str:
    norm = mode.strip().lower()
    if norm not in VALID_CONFIRM_MODES:
        raise ValueError(
            f'Unsupported confirm_mode "{mode}"; expected one of {VALID_CONFIRM_MODES}.'
        )
    return norm


def validate_table_order_policy(policy: str) -> str:
    norm = policy.strip().lower()
    if norm not in ('shortest', 'received'):
        raise ValueError(
            f'Unsupported table_order_policy "{policy}"; expected "shortest" or "received".'
        )
    return norm


@dataclass(frozen=True)
class OrderEntry:
    order_id: str
    table_id: str


@dataclass(frozen=True)
class NavigateAction:
    location: str
    nav_seq: int


@dataclass(frozen=True)
class CancelNavigationAction:
    pass


@dataclass(frozen=True)
class StartTimerAction:
    location: str
    timeout_sec: float
    wait_seq: int = 0


@dataclass(frozen=True)
class CancelTimerAction:
    pass


@dataclass(frozen=True)
class CompleteOrderAction:
    success: bool
    final_state: int
    summary: str
    can_start_next: bool = True
    reset_to_idle: bool = True


@dataclass(frozen=True)
class EngineSnapshot:
    state: int
    state_name: str
    current_target: str
    ordered_tables: List[str] = field(default_factory=list)
    pending_tables: List[str] = field(default_factory=list)
    delivered_tables: List[str] = field(default_factory=list)
    cancelled_tables: List[str] = field(default_factory=list)
    timed_out_tables: List[str] = field(default_factory=list)
    queued_tables: List[str] = field(default_factory=list)
    tray: FrozenSet[str] = field(default_factory=frozenset)
    tray_order_ids: FrozenSet[str] = field(default_factory=frozenset)
    carrying_food: bool = False
    remaining_wait_sec: float = 0.0
    confirm_mode: str = 'manual'
    detail: str = ''


class ButlerEngine:
    """
    Pure-Python state machine built around one tray invariant:

    tray = set of undelivered order IDs/tables picked up at the kitchen.
    - Confirmed delivery removes the order from tray.
    - Skipped, timed-out, or cancelled-after-pickup orders stay on tray.
    - When no active tables remain: non-empty tray -> kitchen -> home; empty tray -> home.
    - Batching: orders accepted before kitchen pickup confirmation join current batch;
      orders accepted after pickup confirmation enter the next-trip queue.
    """

    def __init__(
        self,
        valid_tables: Iterable[str],
        default_confirm_timeout_sec: float = 15.0,
        clock_fn: Optional[Callable[[], float]] = None,
        kitchen_timeout_sec: Optional[float] = None,
        table_timeout_sec: Optional[float] = None,
        table_order_policy: str = 'shortest',
        location_coords: Optional[Dict[str, Tuple[float, float]]] = None,
        max_nav_retries: int = 1,
        confirm_mode: str = 'manual',
    ):
        self._valid_tables: Set[str] = set(valid_tables)
        self._default_timeout = max(0.05, float(default_confirm_timeout_sec))
        k_to = float(kitchen_timeout_sec) if kitchen_timeout_sec is not None else -1.0
        t_to = float(table_timeout_sec) if table_timeout_sec is not None else -1.0
        self._kitchen_timeout_override: float = k_to
        self._table_timeout_override: float = t_to
        self._default_kitchen_timeout = k_to if k_to > 0.0 else self._default_timeout
        self._default_table_timeout = t_to if t_to > 0.0 else self._default_timeout
        self._table_order_policy: str = validate_table_order_policy(table_order_policy)
        self._trip_table_order_policy: str = self._table_order_policy
        self._confirm_mode: str = validate_confirm_mode(confirm_mode)
        self._trip_confirm_mode: str = self._confirm_mode
        self._location_coords: Dict[str, Tuple[float, float]] = (
            {k: (float(v[0]), float(v[1])) for k, v in location_coords.items()}
            if location_coords
            else {}
        )
        self._clock: Callable[[], float] = clock_fn if clock_fn is not None else time.monotonic

        self._state: ButlerState = ButlerState.IDLE
        self._current_target: str = ''
        self._detail: str = 'Ready for orders at home.'
        self._kitchen_timeout_sec: float = self._default_kitchen_timeout
        self._table_timeout_sec: float = self._default_table_timeout
        self._transitions: List[str] = []
        self._active_nav_seq: int = 0
        self._max_nav_retries: int = max(0, int(max_nav_retries))
        self._nav_retry_count: int = 0

        self._waiting_location: Optional[str] = None
        self._wait_seq: int = 0
        self._waiting_seq: int = 0
        self._wait_deadline: float = 0.0

        self._order_seq: int = 0
        self._seen_order_ids: Set[str] = set()
        self._next_queue: List[OrderEntry] = []

        self._ordered: List[str] = []
        self._pending: List[str] = []
        self._delivered: List[str] = []
        self._cancelled: List[str] = []
        self._timed_out: List[str] = []
        self._current_table: Optional[str] = None
        self._table_order_ids: Dict[str, str] = {}
        self._tray: Set[str] = set()
        self._full_order_cancelled: bool = False
        self._nav_failed: bool = False

    def is_idle(self) -> bool:
        return self._state == ButlerState.IDLE

    def state(self) -> int:
        return int(self._state)

    def transitions(self) -> List[str]:
        return list(self._transitions)

    def tray(self) -> FrozenSet[str]:
        return frozenset(self._tray)

    def queued_orders(self) -> List[OrderEntry]:
        return list(self._next_queue)

    def confirm_mode(self) -> str:
        return self._trip_confirm_mode if self._state != ButlerState.IDLE else self._confirm_mode

    def update_config(
        self,
        confirm_mode: Optional[str] = None,
        confirm_timeout_sec: Optional[float] = None,
        kitchen_timeout_sec: Optional[float] = None,
        table_timeout_sec: Optional[float] = None,
        table_order_policy: Optional[str] = None,
        max_nav_retries: Optional[int] = None,
    ) -> None:
        if confirm_mode is not None:
            self._confirm_mode = validate_confirm_mode(confirm_mode)
            if self._state == ButlerState.IDLE:
                self._trip_confirm_mode = self._confirm_mode
        if table_order_policy is not None:
            self._table_order_policy = validate_table_order_policy(table_order_policy)
            if self._state == ButlerState.IDLE:
                self._trip_table_order_policy = self._table_order_policy
        if confirm_timeout_sec is not None:
            self._default_timeout = max(0.05, float(confirm_timeout_sec))
        if kitchen_timeout_sec is not None:
            self._kitchen_timeout_override = float(kitchen_timeout_sec)
        if table_timeout_sec is not None:
            self._table_timeout_override = float(table_timeout_sec)
        self._default_kitchen_timeout = (
            self._kitchen_timeout_override
            if self._kitchen_timeout_override > 0.0
            else self._default_timeout
        )
        self._default_table_timeout = (
            self._table_timeout_override
            if self._table_timeout_override > 0.0
            else self._default_timeout
        )
        if max_nav_retries is not None:
            self._max_nav_retries = max(0, int(max_nav_retries))

    def validate_tables(self, table_ids: Sequence[str]) -> Tuple[bool, List[str], str]:
        if not table_ids:
            return False, [], 'Order must specify at least one table_id.'
        cleaned: List[str] = []
        seen: Set[str] = set()
        for raw in table_ids:
            tid = raw.strip()
            if tid not in self._valid_tables:
                return (
                    False,
                    [],
                    f'Unknown table_id "{tid}". Valid tables: {sorted(self._valid_tables)}',
                )
            if tid in seen:
                return False, [], f'Duplicate table_id "{tid}" in order.'
            seen.add(tid)
            cleaned.append(tid)
        return True, cleaned, 'OK'

    def start_order(
        self,
        table_ids: Sequence[str],
        timeout_override_sec: float = 0.0,
        confirm_mode: Optional[str] = None,
        table_order_policy: Optional[str] = None,
    ) -> Tuple[bool, str, List[object]]:
        if self._state != ButlerState.IDLE:
            return (
                False,
                f'Busy in state {STATE_NAMES[self._state]}; cannot accept new order.',
                [],
            )
        valid, cleaned, msg = self.validate_tables(table_ids)
        if not valid:
            return False, msg, []

        resolved_mode = (
            validate_confirm_mode(confirm_mode) if confirm_mode is not None else None
        )
        resolved_policy = (
            validate_table_order_policy(table_order_policy)
            if table_order_policy is not None
            else None
        )

        entries = []
        for tid in cleaned:
            oid = self._generate_order_id()
            self._seen_order_ids.add(oid)
            entries.append(OrderEntry(order_id=oid, table_id=tid))

        actions = self._begin_trip(
            entries,
            timeout_override_sec=timeout_override_sec,
            confirm_mode=resolved_mode,
            table_order_policy=resolved_policy,
        )
        return True, f'Order started for {cleaned}', actions

    def add_order(
        self, table_id: str, order_id: str = ''
    ) -> Tuple[bool, str, str, List[object]]:
        tid = table_id.strip()
        if not tid or tid not in self._valid_tables:
            return (
                False,
                '',
                f'Unknown table_id "{tid}". Valid tables: {sorted(self._valid_tables)}',
                [],
            )

        if tid in self._active_undelivered_tables():
            return (
                False,
                '',
                f'Table "{tid}" already has an active undelivered order.',
                [],
            )

        oid = order_id.strip()
        if oid:
            if oid in self._seen_order_ids:
                return False, '', f'Duplicate order_id "{oid}".', []
        else:
            oid = self._generate_order_id()
        self._seen_order_ids.add(oid)

        if self._state == ButlerState.FAILED:
            return (
                False,
                '',
                f'Butler is in error state ({STATE_NAMES[self._state]}); '
                'cannot accept new orders.',
                [],
            )

        if self._state == ButlerState.IDLE:
            actions = self._begin_trip([OrderEntry(order_id=oid, table_id=tid)])
            return True, oid, f'Order "{oid}" for "{tid}" started.', actions

        # Kitchen pickup confirmation is the exact batch cutoff.
        if self._state in (
            ButlerState.GOING_TO_KITCHEN,
            ButlerState.WAITING_KITCHEN_CONFIRM,
        ):
            if tid in self._cancelled:
                self._cancelled.remove(tid)
            if tid not in self._ordered:
                self._ordered.append(tid)
            self._pending.append(tid)
            self._table_order_ids[tid] = oid
            self._reorder_pending_tables('kitchen')
            self._detail = f'Added "{tid}" ({oid}) to current kitchen batch.'
            return True, oid, f'Order "{oid}" for "{tid}" joined current batch.', []

        self._next_queue.append(OrderEntry(order_id=oid, table_id=tid))
        pos = len(self._next_queue)
        return (
            True,
            oid,
            f'Order "{oid}" for "{tid}" queued for next trip (position {pos}).',
            [],
        )

    def start_queued_batch(self) -> List[object]:
        if self._state != ButlerState.IDLE or not self._next_queue:
            return []
        entries = list(self._next_queue)
        self._next_queue.clear()
        return self._begin_trip(entries)

    def on_nav_result(
        self, nav_seq: int, location: str, success: bool, message: str
    ) -> List[object]:
        if nav_seq != self._active_nav_seq:
            return []

        actions: List[object] = []

        if not success and self._state in (
            ButlerState.GOING_TO_KITCHEN,
            ButlerState.GOING_TO_TABLE,
            ButlerState.RETURNING_TO_KITCHEN,
            ButlerState.RETURNING_HOME,
        ):
            if self._nav_retry_count < self._max_nav_retries:
                self._nav_retry_count += 1
                self._detail = (
                    f'Navigation to {location} failed ({message}); '
                    f'retrying ({self._nav_retry_count}/{self._max_nav_retries}).'
                )
                return [NavigateAction(location, self._next_nav_seq())]
            self._nav_retry_count = 0

        if self._state == ButlerState.GOING_TO_KITCHEN:
            if success:
                if self._requires_kitchen_confirm():
                    k_timeout = self._timeout_for('kitchen')
                    self._transition(
                        ButlerState.WAITING_KITCHEN_CONFIRM,
                        'kitchen',
                        f'Arrived at kitchen. Waiting up to {k_timeout:.1f}s '
                        'for pickup confirmation.',
                    )
                    actions.append(self._begin_wait('kitchen'))
                else:
                    actions.extend(
                        self._complete_kitchen_pickup(
                            'Collected food automatically at kitchen.'
                        )
                    )
            else:
                self._nav_failed = True
                self._pending.clear()
                actions.extend(
                    self._advance_after_stop(f'Failed to reach kitchen ({message}).')
                )
            return actions

        if self._state == ButlerState.GOING_TO_TABLE:
            if success:
                if self._requires_table_confirm():
                    t_timeout = self._timeout_for(location)
                    self._transition(
                        ButlerState.WAITING_TABLE_CONFIRM,
                        location,
                        f'Arrived at {location}. Waiting up to {t_timeout:.1f}s '
                        'for delivery confirmation.',
                    )
                    actions.append(self._begin_wait(location))
                else:
                    actions.extend(
                        self._complete_table_delivery(
                            location, f'Delivered automatically to {location}.'
                        )
                    )
            else:
                self._nav_failed = True
                if self._current_table == location:
                    self._current_table = None
                if location not in self._timed_out:
                    self._timed_out.append(location)
                # Failed order stays on tray
                actions.extend(
                    self._advance_after_stop(f'Failed to reach {location} ({message}).')
                )
            return actions

        if self._state == ButlerState.RETURNING_TO_KITCHEN:
            if success:
                self._tray.clear()
                prefix = 'Unloaded undelivered food at kitchen.'
            else:
                self._nav_failed = True
                prefix = f'Failed returning to kitchen ({message}).'
            self._transition(
                ButlerState.RETURNING_HOME, 'home', f'{prefix} Returning home.'
            )
            actions.append(NavigateAction('home', self._next_nav_seq()))
            return actions

        if self._state == ButlerState.RETURNING_HOME:
            if not success:
                self._nav_failed = True
                summary = f'Return home failed: {message}'
                self._transition(
                    ButlerState.FAILED, 'home', f'Failed returning home ({message}).'
                )
                actions.append(
                    CompleteOrderAction(
                        False, int(ButlerState.FAILED), summary, can_start_next=False
                    )
                )
            else:
                ok, final_state, summary = self._finalize_at_home()
                actions.append(
                    CompleteOrderAction(ok, final_state, summary, can_start_next=True)
                )
            return actions

        return actions

    def on_confirm(self, location: str, accept: bool) -> Tuple[bool, str, List[object]]:
        if self._waiting_location is None:
            return False, 'Robot is not currently waiting for confirmation.', []
        req_loc = location.strip()
        if req_loc and req_loc != self._waiting_location:
            return (
                False,
                f'Confirmation location mismatch: expected "{self._waiting_location}", '
                f'got "{req_loc}".',
                [],
            )

        resolved_loc = self._waiting_location
        self._clear_wait()
        actions: List[object] = [CancelTimerAction()]

        if accept:
            if (
                self._state == ButlerState.WAITING_KITCHEN_CONFIRM
                and resolved_loc == 'kitchen'
            ):
                actions.extend(self._complete_kitchen_pickup('Kitchen confirmed food pickup.'))
            elif (
                self._state == ButlerState.WAITING_TABLE_CONFIRM
                and resolved_loc == self._current_table
            ):
                actions.extend(
                    self._complete_table_delivery(resolved_loc, f'Delivered to {resolved_loc}.')
                )
            return True, f'Confirmed at "{resolved_loc}".', actions

        actions.extend(self._resolve_unconfirmed(resolved_loc, 'was rejected'))
        return True, f'Rejected at "{resolved_loc}".', actions

    def on_timeout(self, location: str, wait_seq: Optional[int] = None) -> List[object]:
        if self._waiting_location != location:
            return []
        if wait_seq is not None and wait_seq != self._waiting_seq:
            return []
        self._clear_wait()
        return self._resolve_unconfirmed(location, 'timed out')

    def on_cancel(
        self, table_ids: Sequence[str]
    ) -> Tuple[bool, List[str], str, List[object]]:
        if self._state in (
            ButlerState.IDLE,
            ButlerState.COMPLETED,
            ButlerState.CANCELLED,
            ButlerState.FAILED,
        ):
            return False, [], 'No active order to cancel.', []

        if self._state in (ButlerState.RETURNING_TO_KITCHEN, ButlerState.RETURNING_HOME):
            return False, [], f'Already returning ({STATE_NAMES[self._state]}).', []

        newly_cancelled, active_cancelled, err = self._apply_cancel(table_ids)
        if err is not None:
            return False, [], err, []

        actions: List[object] = []
        if self._state in (
            ButlerState.GOING_TO_KITCHEN,
            ButlerState.WAITING_KITCHEN_CONFIRM,
        ):
            if not self._pending:
                if self._waiting_location is not None:
                    self._clear_wait()
                    actions.append(CancelTimerAction())
                if self._state == ButlerState.GOING_TO_KITCHEN:
                    actions.append(CancelNavigationAction())
                actions.extend(
                    self._advance_after_stop('Order cancelled before kitchen pickup.')
                )
            else:
                self._detail = (
                    f'Cancelled pending table(s) {newly_cancelled}; '
                    f'continuing to {self._current_target}.'
                )
            msg = (
                'Full order cancellation accepted.'
                if not table_ids
                else f'Cancelled tables: {newly_cancelled}'
            )
            return True, newly_cancelled, msg, actions

        if active_cancelled:
            if self._waiting_location is not None:
                self._clear_wait()
                actions.append(CancelTimerAction())
            if self._state == ButlerState.GOING_TO_TABLE:
                actions.append(CancelNavigationAction())
            prefix = (
                'Order cancelled after pickup.'
                if self._full_order_cancelled
                else f'Cancelled {newly_cancelled}.'
            )
            actions.extend(self._advance_after_stop(prefix))
        else:
            self._detail = (
                f'Cancelled pending table(s) {newly_cancelled}; '
                f'continuing to {self._current_target}.'
            )

        msg = (
            'Full order cancellation accepted.'
            if not table_ids
            else f'Cancelled tables: {newly_cancelled}'
        )
        return True, newly_cancelled, msg, actions

    def on_cancel_failed(self, reason: str) -> List[object]:
        if self._state in (
            ButlerState.IDLE,
            ButlerState.COMPLETED,
            ButlerState.CANCELLED,
            ButlerState.FAILED,
        ):
            return []
        self._nav_failed = True
        self._pending.clear()
        self._current_table = None
        self._clear_wait()
        self._next_nav_seq()
        summary = f'Cancellation failed: {reason}'
        self._transition(ButlerState.FAILED, 'cancel_error', summary)
        return [
            CancelTimerAction(),
            CompleteOrderAction(
                False,
                int(ButlerState.FAILED),
                summary,
                can_start_next=False,
                reset_to_idle=False,
            ),
        ]

    def reset_to_idle(self) -> None:
        self._state = ButlerState.IDLE
        self._current_target = ''
        self._detail = 'Ready for orders at home.'
        self._trip_confirm_mode = self._confirm_mode
        self._trip_table_order_policy = self._table_order_policy
        self._clear_wait()
        self._reset_order_data()

    def snapshot(self) -> EngineSnapshot:
        rem = 0.0
        if self._waiting_location is not None:
            rem = max(0.0, self._wait_deadline - self._clock())
        return EngineSnapshot(
            state=int(self._state),
            state_name=STATE_NAMES[self._state],
            current_target=self._current_target,
            ordered_tables=list(self._ordered),
            pending_tables=list(self._pending),
            delivered_tables=list(self._delivered),
            cancelled_tables=list(self._cancelled),
            timed_out_tables=list(self._timed_out),
            queued_tables=[entry.table_id for entry in self._next_queue],
            tray=frozenset(self._tray),
            tray_order_ids=frozenset(
                self._table_order_ids[t] for t in self._tray if t in self._table_order_ids
            ),
            carrying_food=bool(self._tray),
            remaining_wait_sec=float(rem),
            confirm_mode=self.confirm_mode(),
            detail=self._detail,
        )

    def _begin_trip(
        self,
        entries: Sequence[OrderEntry],
        timeout_override_sec: float = 0.0,
        confirm_mode: Optional[str] = None,
        table_order_policy: Optional[str] = None,
    ) -> List[object]:
        self._reset_order_data()
        self._trip_confirm_mode = confirm_mode if confirm_mode is not None else self._confirm_mode
        self._trip_table_order_policy = (
            table_order_policy if table_order_policy is not None else self._table_order_policy
        )
        if timeout_override_sec > 0.0:
            override = max(0.05, float(timeout_override_sec))
            self._kitchen_timeout_sec = override
            self._table_timeout_sec = override
        else:
            self._kitchen_timeout_sec = self._default_kitchen_timeout
            self._table_timeout_sec = self._default_table_timeout
        for entry in entries:
            self._ordered.append(entry.table_id)
            self._pending.append(entry.table_id)
            self._table_order_ids[entry.table_id] = entry.order_id
        self._reorder_pending_tables('kitchen')
        self._transitions = [ButlerState.IDLE.name]

        self._transition(
            ButlerState.GOING_TO_KITCHEN,
            'kitchen',
            f'Order accepted for {self._ordered} (mode={self._trip_confirm_mode}). '
            'Navigating to kitchen.',
        )
        return [NavigateAction('kitchen', self._next_nav_seq())]

    def _requires_kitchen_confirm(self) -> bool:
        return self._trip_confirm_mode in ('manual', 'kitchen_only')

    def _requires_table_confirm(self) -> bool:
        return self._trip_confirm_mode in ('manual', 'table_only')

    def _complete_kitchen_pickup(self, prefix: str) -> List[object]:
        self._reorder_pending_tables('kitchen')
        self._tray.update(self._pending)
        return self._advance_after_stop(prefix)

    def _complete_table_delivery(self, table_id: str, prefix: str) -> List[object]:
        self._current_table = None
        self._tray.discard(table_id)
        if table_id not in self._delivered:
            self._delivered.append(table_id)
        return self._advance_after_stop(prefix)

    def _generate_order_id(self) -> str:
        while True:
            self._order_seq += 1
            candidate = f'order_{self._order_seq}'
            if candidate not in self._seen_order_ids:
                return candidate

    def _active_undelivered_tables(self) -> Set[str]:
        active: Set[str] = set(self._pending)
        if self._current_table is not None:
            active.add(self._current_table)
        for entry in self._next_queue:
            active.add(entry.table_id)
        return active

    def _timeout_for(self, location: str) -> float:
        raw = self._kitchen_timeout_sec if location == 'kitchen' else self._table_timeout_sec
        return max(0.05, raw)

    def _reorder_pending_tables(self, start_loc: str) -> None:
        if self._trip_table_order_policy != 'shortest' or len(self._pending) <= 1:
            return
        if not self._location_coords or start_loc not in self._location_coords:
            return
        if any(t not in self._location_coords for t in self._pending):
            return

        def dist(a: str, b: str) -> float:
            ax, ay = self._location_coords[a]
            bx, by = self._location_coords[b]
            return math.hypot(bx - ax, by - ay)

        if len(self._pending) <= 7:
            best_order = list(self._pending)
            best_cost = float('inf')
            for perm in itertools.permutations(self._pending):
                cost = dist(start_loc, perm[0])
                for idx in range(len(perm) - 1):
                    cost += dist(perm[idx], perm[idx + 1])
                if cost < best_cost:
                    best_cost = cost
                    best_order = list(perm)
            self._pending = best_order
        else:
            remaining = list(self._pending)
            ordered: List[str] = []
            cur = start_loc
            while remaining:
                nxt = min(remaining, key=lambda tbl: dist(cur, tbl))
                ordered.append(nxt)
                remaining.remove(nxt)
                cur = nxt
            self._pending = ordered

    def _begin_wait(self, location: str) -> StartTimerAction:
        timeout = self._timeout_for(location)
        self._wait_seq += 1
        self._waiting_location = location
        self._waiting_seq = self._wait_seq
        self._wait_deadline = self._clock() + timeout
        return StartTimerAction(location, timeout, self._wait_seq)

    def _clear_wait(self) -> None:
        self._waiting_location = None
        self._waiting_seq = 0
        self._wait_deadline = 0.0

    def _next_nav_seq(self) -> int:
        self._active_nav_seq += 1
        return self._active_nav_seq

    def _transition(self, new_state: ButlerState, target: str, detail: str) -> None:
        self._state = new_state
        self._current_target = target
        self._detail = detail
        self._nav_retry_count = 0
        self._transitions.append(STATE_NAMES[new_state])

    def _advance_after_stop(self, prefix: str) -> List[object]:
        """Single generic routing rule driven solely by pending tables and tray set."""
        if self._pending:
            next_table = self._pending.pop(0)
            self._current_table = next_table
            self._transition(
                ButlerState.GOING_TO_TABLE,
                next_table,
                f'{prefix} Navigating to {next_table}.',
            )
            return [NavigateAction(next_table, self._next_nav_seq())]

        if self._tray:
            self._transition(
                ButlerState.RETURNING_TO_KITCHEN,
                'kitchen',
                f'{prefix} Returning to kitchen with undelivered food.',
            )
            return [NavigateAction('kitchen', self._next_nav_seq())]

        self._transition(
            ButlerState.RETURNING_HOME,
            'home',
            f'{prefix} Returning home.',
        )
        return [NavigateAction('home', self._next_nav_seq())]

    def _resolve_unconfirmed(self, location: str, reason: str) -> List[object]:
        if self._state == ButlerState.WAITING_KITCHEN_CONFIRM and location == 'kitchen':
            # No pickup occurred -> tray stays empty; clear pending so single rule routes home.
            self._pending.clear()
            return self._advance_after_stop(
                f'Kitchen confirmation {reason}. No food collected.'
            )

        if self._state == ButlerState.WAITING_TABLE_CONFIRM and location == self._current_table:
            self._current_table = None
            if location not in self._timed_out:
                self._timed_out.append(location)
            # Timed-out / rejected order stays on tray.
            return self._advance_after_stop(f'Confirmation at {location} {reason}.')

        return []

    def _apply_cancel(
        self, table_ids: Sequence[str]
    ) -> Tuple[List[str], bool, Optional[str]]:
        newly_cancelled: List[str] = []
        active_cancelled = False

        if not table_ids:
            self._full_order_cancelled = True
            if self._current_table is not None:
                newly_cancelled.append(self._current_table)
                if self._current_table not in self._cancelled:
                    self._cancelled.append(self._current_table)
                self._current_table = None
                active_cancelled = True
            while self._pending:
                tid = self._pending.pop(0)
                newly_cancelled.append(tid)
                if tid not in self._cancelled:
                    self._cancelled.append(tid)
            return newly_cancelled, True, None

        for raw in table_ids:
            tid = raw.strip()
            if tid not in self._ordered:
                return [], False, f'Table "{tid}" is not part of the active order.'
            if tid in self._delivered:
                return [], False, f'Table "{tid}" has already been delivered.'

        for raw in table_ids:
            tid = raw.strip()
            if self._current_table == tid:
                self._current_table = None
                active_cancelled = True
                if tid not in self._cancelled:
                    self._cancelled.append(tid)
                newly_cancelled.append(tid)
            elif tid in self._pending:
                self._pending.remove(tid)
                if tid not in self._cancelled:
                    self._cancelled.append(tid)
                newly_cancelled.append(tid)

        if not newly_cancelled:
            return [], False, 'Requested tables were already cancelled or timed out.'

        if (
            not self._pending
            and self._current_table is None
            and not self._delivered
            and not self._timed_out
        ):
            self._full_order_cancelled = True

        return newly_cancelled, active_cancelled, None

    def _finalize_at_home(self) -> Tuple[bool, int, str]:
        if self._full_order_cancelled and not self._delivered:
            summary = f'Order cancelled ({self._cancelled}). Returned safely home.'
            self._transition(ButlerState.CANCELLED, 'home', summary)
            return False, int(ButlerState.CANCELLED), summary

        if self._delivered and not self._nav_failed:
            summary = (
                f'Delivered: {self._delivered}, '
                f'Cancelled: {self._cancelled}, '
                f'Timed out: {self._timed_out}. Returned home.'
            )
            self._transition(ButlerState.COMPLETED, 'home', summary)
            return True, int(ButlerState.COMPLETED), summary

        summary = (
            f'Order incomplete (delivered={self._delivered}, '
            f'cancelled={self._cancelled}, timed_out={self._timed_out}, '
            f'nav_failed={self._nav_failed}). Returned home.'
        )
        self._transition(ButlerState.FAILED, 'home', summary)
        return False, int(ButlerState.FAILED), summary

    def _reset_order_data(self) -> None:
        self._ordered = []
        self._pending = []
        self._delivered = []
        self._cancelled = []
        self._timed_out = []
        self._current_table = None
        self._table_order_ids = {}
        self._tray = set()
        self._full_order_cancelled = False
        self._nav_failed = False
        self._nav_retry_count = 0
