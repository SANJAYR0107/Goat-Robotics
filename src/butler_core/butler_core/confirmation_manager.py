"""Kitchen and table confirmation handling with non-blocking ROS timers."""

import threading
import time
from typing import Callable, Optional, Tuple


class ConfirmationManager:
    """Manages a single active confirmation wait using a ROS timer."""

    def __init__(self, node, callback_group=None):
        self._node = node
        self._callback_group = callback_group
        self._lock = threading.RLock()
        self._shutting_down = False
        self._active = False
        self._expected_location = ''
        self._timeout_sec = 0.0
        self._deadline_sec = 0.0
        self._timer = None
        self._on_confirm: Optional[Callable[[str], None]] = None
        self._on_timeout: Optional[Callable[[str], None]] = None
        self._on_reject: Optional[Callable[[str], None]] = None

    def begin_wait(
        self,
        expected_location: str,
        timeout_sec: float,
        on_confirm: Callable[[str], None],
        on_timeout: Callable[[str], None],
        on_reject: Callable[[str], None],
    ) -> None:
        with self._lock:
            self._cancel_timer_locked()
            if self._shutting_down:
                return
            self._active = True
            self._expected_location = expected_location
            self._timeout_sec = max(0.05, float(timeout_sec))
            self._deadline_sec = self._now_sec() + self._timeout_sec
            self._on_confirm = on_confirm
            self._on_timeout = on_timeout
            self._on_reject = on_reject
            try:
                self._timer = self._node.create_timer(
                    self._timeout_sec,
                    self._timer_cb,
                    callback_group=self._callback_group,
                )
            except Exception:
                self._active = False
                self._timer = None
                self._clear_callbacks_locked()

    def handle_confirm(self, location: str, accept: bool) -> Tuple[bool, str]:
        cb = None
        resolved_loc = ''
        with self._lock:
            if not self._active:
                return False, 'Robot is not currently waiting for confirmation.'
            req_loc = location.strip()
            if req_loc and req_loc != self._expected_location:
                return (
                    False,
                    f'Confirmation location mismatch: expected "{self._expected_location}", '
                    f'got "{req_loc}".',
                )
            resolved_loc = self._expected_location
            self._active = False
            self._cancel_timer_locked()
            cb = self._on_confirm if accept else self._on_reject
            self._clear_callbacks_locked()

        if cb is not None:
            cb(resolved_loc)

        if accept:
            return True, f'Confirmed at "{resolved_loc}".'
        return True, f'Rejected at "{resolved_loc}".'

    def cancel_wait(self) -> None:
        with self._lock:
            self._active = False
            self._cancel_timer_locked()
            self._clear_callbacks_locked()

    def shutdown(self) -> None:
        with self._lock:
            self._shutting_down = True
            self._active = False
            self._cancel_timer_locked()
            self._clear_callbacks_locked()

    def is_waiting(self) -> bool:
        with self._lock:
            return self._active

    def remaining_sec(self) -> float:
        with self._lock:
            if not self._active:
                return 0.0
            return max(0.0, self._deadline_sec - self._now_sec())

    def _now_sec(self) -> float:
        try:
            ns = self._node.get_clock().now().nanoseconds
            if ns > 0:
                return ns / 1e9
        except Exception:
            pass
        return time.monotonic()

    def _timer_cb(self) -> None:
        cb = None
        loc = ''
        with self._lock:
            if self._shutting_down or not self._active:
                self._cancel_timer_locked()
                return
            self._active = False
            loc = self._expected_location
            self._cancel_timer_locked()
            cb = self._on_timeout
            self._clear_callbacks_locked()

        if cb is not None:
            try:
                cb(loc)
            except RuntimeError:
                pass

    def _cancel_timer_locked(self) -> None:
        if self._timer is not None:
            try:
                self._timer.cancel()
                self._node.destroy_timer(self._timer)
            except Exception:
                pass
            self._timer = None

    def _clear_callbacks_locked(self) -> None:
        self._on_confirm = None
        self._on_timeout = None
        self._on_reject = None
