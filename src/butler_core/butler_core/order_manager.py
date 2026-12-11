"""Order and tray state view for the Restaurant Butler Robot."""

from dataclasses import dataclass, field
from typing import FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple


@dataclass
class OrderSnapshot:
    """Immutable view of current order tracking state."""

    ordered_tables: List[str] = field(default_factory=list)
    pending_tables: List[str] = field(default_factory=list)
    delivered_tables: List[str] = field(default_factory=list)
    cancelled_tables: List[str] = field(default_factory=list)
    timed_out_tables: List[str] = field(default_factory=list)
    current_table: Optional[str] = None
    tray: FrozenSet[str] = field(default_factory=frozenset)
    carrying_food: bool = False
    full_order_cancelled: bool = False
    nav_failed: bool = False


class OrderManager:
    """Tracks ordered, pending, delivered, cancelled, timed-out tables and onboard tray."""

    def __init__(self, valid_tables: Iterable[str]):
        self._valid_tables: Set[str] = set(valid_tables)
        self.reset()

    def reset(self) -> None:
        self._ordered: List[str] = []
        self._pending: List[str] = []
        self._delivered: List[str] = []
        self._cancelled: List[str] = []
        self._timed_out: List[str] = []
        self._current_table: Optional[str] = None
        self._tray: Set[str] = set()
        self._full_order_cancelled: bool = False
        self._nav_failed: bool = False

    def valid_tables(self) -> List[str]:
        return sorted(self._valid_tables)

    def validate_tables(self, table_ids: Sequence[str]) -> Tuple[bool, List[str], str]:
        """Validate requested tables, preserving order and rejecting unknowns/duplicates."""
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

    def sync_from_engine(self, eng_snap) -> None:
        """Mirror state from ButlerEngine snapshot without duplicating transition logic."""
        self._ordered = list(eng_snap.ordered_tables)
        self._pending = list(eng_snap.pending_tables)
        self._delivered = list(eng_snap.delivered_tables)
        self._cancelled = list(eng_snap.cancelled_tables)
        self._timed_out = list(eng_snap.timed_out_tables)
        self._tray = set(eng_snap.tray)
        self._full_order_cancelled = bool(
            self._ordered
            and not self._pending
            and not self._delivered
            and not self._timed_out
            and bool(self._cancelled)
        )

    def has_undelivered_food(self) -> bool:
        return bool(self._tray)

    def snapshot(self) -> OrderSnapshot:
        return OrderSnapshot(
            ordered_tables=list(self._ordered),
            pending_tables=list(self._pending),
            delivered_tables=list(self._delivered),
            cancelled_tables=list(self._cancelled),
            timed_out_tables=list(self._timed_out),
            current_table=self._current_table,
            tray=frozenset(self._tray),
            carrying_food=bool(self._tray),
            full_order_cancelled=self._full_order_cancelled,
            nav_failed=self._nav_failed,
        )
