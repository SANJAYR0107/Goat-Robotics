"""Asynchronous Nav2 NavigateToPose action client wrapper."""

import math
import threading
from typing import Callable, Dict, Optional, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import yaml


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert planar yaw (radians) to geometry_msgs/Quaternion without external deps."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def load_locations(locations_file: str) -> Dict[str, Dict[str, float]]:
    """Load named map poses from locations.yaml."""
    with open(locations_file, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    frame_id = data.get('frame_id', 'map')
    raw_locs = data.get('locations', {})
    parsed: Dict[str, Dict[str, float]] = {}
    for name, vals in raw_locs.items():
        parsed[name] = {
            'frame_id': frame_id,
            'x': float(vals['x']),
            'y': float(vals['y']),
            'yaw': float(vals.get('yaw', 0.0)),
        }
    return parsed


class NavigationClient:
    """Non-blocking wrapper over Nav2 /navigate_to_pose action server."""

    def __init__(
        self,
        node,
        locations_file: str,
        callback_group=None,
        cancel_result_timeout_sec: float = 5.0,
    ):
        self._node = node
        self._cb_group = callback_group
        self._cancel_result_timeout_sec = max(0.05, float(cancel_result_timeout_sec))
        self._locations = load_locations(locations_file)
        self._client = ActionClient(
            node,
            NavigateToPose,
            '/navigate_to_pose',
            callback_group=callback_group,
        )
        self._lock = threading.RLock()
        self._shutting_down = False
        self._goal_seq = 0
        self._active_goal_handle = None
        self._active_on_done: Optional[Callable[[bool, int, str], None]] = None
        self._in_flight_seq: Optional[int] = None
        self._canceling = False
        self._cancel_requested = False
        self._canceling_seq: Optional[int] = None
        self._cancel_retry_count = 0
        self._cancel_failed = False
        self._watchdog_token = 0
        self._active_watchdog_token = 0
        self._cancel_watchdog_timer = None
        self._event_submitter: Optional[Callable[[Callable[[], None]], None]] = None
        self._on_cancel_error: Optional[Callable[[str], None]] = None
        self._queued_goal: Optional[Tuple[int, str, Callable[[bool, int, str], None]]] = None

    def set_event_submitter(self, submitter: Callable[[Callable[[], None]], None]) -> None:
        with self._lock:
            self._event_submitter = submitter

    def set_cancel_error_callback(self, callback: Callable[[str], None]) -> None:
        with self._lock:
            self._on_cancel_error = callback

    def is_canceling(self) -> bool:
        with self._lock:
            return self._canceling

    def has_cancel_error(self) -> bool:
        with self._lock:
            return self._cancel_failed

    def set_cancel_result_timeout(self, timeout_sec: float) -> None:
        with self._lock:
            self._cancel_result_timeout_sec = max(0.05, float(timeout_sec))

    def cancel_retry_count(self) -> int:
        with self._lock:
            return self._cancel_retry_count

    def has_queued_goal(self) -> bool:
        with self._lock:
            return self._queued_goal is not None

    def is_server_ready(self) -> bool:
        with self._lock:
            if self._shutting_down:
                return False
        try:
            return bool(self._client.server_is_ready())
        except Exception:
            return False

    def shutdown(self) -> None:
        """Stop timers and prevent new goals or callbacks during node destruction."""
        with self._lock:
            self._shutting_down = True
            self._queued_goal = None
            self._active_on_done = None
            self._invalidate_cancel_watchdog_locked()

    def _safe_log(self, level: str, msg: str) -> None:
        with self._lock:
            if self._shutting_down:
                return
        try:
            logger = self._node.get_logger()
            getattr(logger, level)(msg)
        except Exception:
            pass

    def location_names(self):
        return list(self._locations.keys())

    def has_location(self, name: str) -> bool:
        return name in self._locations

    def location_coords(self) -> Dict[str, Tuple[float, float]]:
        return {name: (vals['x'], vals['y']) for name, vals in self._locations.items()}

    def send_goal(self, location_name: str, on_done: Callable[[bool, int, str], None]) -> bool:
        """
        Send an asynchronous Nav2 NavigateToPose goal without blocking the caller.

        If a previous Nav2 goal is still canceling, queues this goal until Nav2
        finishes canceling so bt_navigator does not abort the replacement goal.
        """
        with self._lock:
            if self._shutting_down:
                return False

        if location_name not in self._locations:
            self._safe_log('error', f'Unknown navigation location: {location_name}')
            on_done(False, GoalStatus.STATUS_ABORTED, f'Unknown location: {location_name}')
            return False

        try:
            server_ready = bool(self._client.server_is_ready())
        except Exception as exc:
            with self._lock:
                if self._shutting_down:
                    return False
            self._safe_log('error', f'Nav2 server check failed: {exc}')
            on_done(False, GoalStatus.STATUS_ABORTED, f'Nav2 action server error: {exc}')
            return False

        if not server_ready:
            self._safe_log('error', 'Nav2 /navigate_to_pose action server unavailable.')
            on_done(False, GoalStatus.STATUS_ABORTED, 'Nav2 action server unavailable')
            return False

        with self._lock:
            if self._shutting_down:
                return False
            if self._cancel_failed:
                self._safe_log(
                    'error',
                    f'Refusing Nav2 goal [{location_name}]: '
                    'previous cancellation did not confirm.',
                )
                return False
            self._goal_seq += 1
            seq = self._goal_seq
            if self._canceling or self._in_flight_seq is not None:
                self._safe_log(
                    'info',
                    f'Queueing Nav2 goal [{location_name}] until active goal finishes canceling.',
                )
                self._queued_goal = (seq, location_name, on_done)
                return True
            self._in_flight_seq = seq
            self._active_goal_handle = None
            self._active_on_done = on_done
            self._cancel_requested = False

        self._dispatch_goal(seq, location_name)
        return True

    def cancel_active_goal(self) -> bool:
        """Request asynchronous cancellation of the current Nav2 goal with watchdog."""
        gh = None
        with self._lock:
            if self._shutting_down:
                return False
            self._goal_seq += 1
            self._queued_goal = None
            self._active_on_done = None
            if self._in_flight_seq is None or self._cancel_failed:
                return False
            self._cancel_requested = True
            if not self._canceling:
                self._canceling = True
                self._canceling_seq = self._in_flight_seq
                self._cancel_retry_count = 0
                self._start_cancel_watchdog_locked()
            gh = self._active_goal_handle

        if gh is not None:
            self._safe_log('info', 'Requesting cancellation of active Nav2 goal.')
            try:
                cancel_fut = gh.cancel_goal_async()
                cancel_fut.add_done_callback(self._on_cancel_response)
            except Exception as exc:
                self._safe_log('warn', f'Nav2 cancel_goal_async failed: {exc}')
            return True
        return True

    def _run_on_event_queue(self, fn: Callable[[], None]) -> None:
        with self._lock:
            if self._shutting_down:
                return
            submitter = self._event_submitter
        if submitter is not None:
            try:
                submitter(fn)
            except RuntimeError:
                return
        else:
            fn()

    def _start_cancel_watchdog_locked(self) -> int:
        self._stop_watchdog_timer_locked()
        if self._shutting_down:
            return 0
        self._watchdog_token += 1
        self._active_watchdog_token = self._watchdog_token
        token = self._active_watchdog_token
        try:
            self._cancel_watchdog_timer = self._node.create_timer(
                self._cancel_result_timeout_sec,
                lambda t=token: self._on_watchdog_timer(t),
                callback_group=self._cb_group,
            )
        except Exception:
            self._cancel_watchdog_timer = None
            return 0
        return token

    def _invalidate_cancel_watchdog_locked(self) -> None:
        self._active_watchdog_token = 0
        self._stop_watchdog_timer_locked()

    def _stop_watchdog_timer_locked(self) -> None:
        if self._cancel_watchdog_timer is not None:
            try:
                self._cancel_watchdog_timer.cancel()
                self._node.destroy_timer(self._cancel_watchdog_timer)
            except Exception:
                pass
            self._cancel_watchdog_timer = None

    def _on_watchdog_timer(self, token: int) -> None:
        with self._lock:
            if self._shutting_down or token != self._active_watchdog_token:
                return
            self._stop_watchdog_timer_locked()
        self._run_on_event_queue(lambda t=token: self._handle_watchdog_timeout(t))

    def _handle_watchdog_timeout(self, token: int) -> None:
        gh = None
        err_cb = None
        err_msg = ''
        seq = None
        retrying = False

        with self._lock:
            if (
                self._shutting_down
                or token != self._active_watchdog_token
                or not self._canceling
                or self._cancel_failed
            ):
                return
            seq = self._canceling_seq
            gh = self._active_goal_handle
            if self._cancel_retry_count == 0:
                self._cancel_retry_count = 1
                self._start_cancel_watchdog_locked()
                retrying = True
            else:
                self._invalidate_cancel_watchdog_locked()
                self._cancel_failed = True
                self._queued_goal = None
                err_cb = self._on_cancel_error
                err_msg = (
                    f'Nav2 cancel result watchdog expired twice '
                    f'({self._cancel_result_timeout_sec:.2f}s x2) for seq={seq}; '
                    'freezing recovery without dispatching replacement goal.'
                )

        if retrying:
            self._safe_log(
                'warn',
                f'Nav2 cancel result timeout ({self._cancel_result_timeout_sec:.2f}s) '
                f'for seq={seq}; retrying cancel_goal_async() once (1/1).',
            )
            if gh is not None:
                try:
                    cancel_fut = gh.cancel_goal_async()
                    cancel_fut.add_done_callback(self._on_cancel_response)
                except Exception as exc:
                    self._safe_log('warn', f'Nav2 retry cancel_goal_async failed: {exc}')
            return

        self._safe_log('error', err_msg)
        if err_cb is not None:
            err_cb(err_msg)

    def _dispatch_goal(self, seq: int, location_name: str) -> None:
        with self._lock:
            if self._shutting_down:
                return
        try:
            if not self._client.server_is_ready():
                self._safe_log(
                    'error',
                    f'Nav2 /navigate_to_pose action server unavailable for [{location_name}].',
                )
                self._finish_goal(
                    seq, False, GoalStatus.STATUS_ABORTED, 'Nav2 action server unavailable'
                )
                return

            loc = self._locations[location_name]
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = str(loc['frame_id'])
            goal.pose.header.stamp = self._node.get_clock().now().to_msg()
            goal.pose.pose.position.x = loc['x']
            goal.pose.pose.position.y = loc['y']
            goal.pose.pose.position.z = 0.0
            goal.pose.pose.orientation = yaw_to_quaternion(loc['yaw'])

            self._safe_log(
                'info',
                f'Sending Nav2 goal [{location_name}] -> '
                f'({loc["x"]:.2f}, {loc["y"]:.2f}, yaw={loc["yaw"]:.2f})',
            )
            send_future = self._client.send_goal_async(goal)
            send_future.add_done_callback(
                lambda fut, s=seq, name=location_name: self._on_goal_response(fut, s, name)
            )
        except Exception as exc:
            with self._lock:
                if self._shutting_down:
                    return
            self._safe_log('error', f'Failed dispatching Nav2 goal [{location_name}]: {exc}')
            self._finish_goal(
                seq, False, GoalStatus.STATUS_ABORTED, f'Goal dispatch failed: {exc}'
            )

    def _on_cancel_response(self, future) -> None:
        with self._lock:
            if self._shutting_down:
                return
        try:
            future.result()
        except Exception as exc:
            self._safe_log('warn', f'Nav2 cancel_goal_async warning: {exc}')

    def _on_goal_response(self, future, seq: int, location_name: str) -> None:
        with self._lock:
            if self._shutting_down:
                return
        goal_handle = None
        err = None
        try:
            goal_handle = future.result()
        except Exception as exc:
            err = exc
        self._run_on_event_queue(
            lambda: self._process_goal_response(seq, location_name, goal_handle, err)
        )

    def _process_goal_response(self, seq: int, location_name: str, goal_handle, err) -> None:
        with self._lock:
            if self._shutting_down:
                return
        if err is not None:
            self._finish_goal(
                seq, False, GoalStatus.STATUS_ABORTED, f'Goal send failed: {err}'
            )
            return

        if not goal_handle.accepted:
            self._finish_goal(
                seq,
                False,
                GoalStatus.STATUS_ABORTED,
                f'Nav2 rejected goal to {location_name}',
            )
            return

        cancel_now = False
        with self._lock:
            if self._shutting_down or seq != self._in_flight_seq or self._cancel_failed:
                return
            self._active_goal_handle = goal_handle
            cancel_now = self._cancel_requested

        if cancel_now:
            self._safe_log('info', f'Cancelling newly accepted Nav2 goal to {location_name}.')
            try:
                cancel_fut = goal_handle.cancel_goal_async()
                cancel_fut.add_done_callback(self._on_cancel_response)
            except Exception as exc:
                self._safe_log('warn', f'Nav2 cancel_goal_async warning: {exc}')

        try:
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda fut, s=seq, name=location_name: self._on_result(fut, s, name)
            )
        except Exception as exc:
            with self._lock:
                if self._shutting_down:
                    return
            self._finish_goal(
                seq, False, GoalStatus.STATUS_ABORTED, f'Goal result setup failed: {exc}'
            )

    def _on_result(self, future, seq: int, location_name: str) -> None:
        with self._lock:
            if self._shutting_down:
                return
        status = GoalStatus.STATUS_ABORTED
        err = None
        try:
            wrapped = future.result()
            status = wrapped.status
        except Exception as exc:
            err = exc
        self._run_on_event_queue(
            lambda: self._process_goal_result(seq, location_name, status, err)
        )

    def _process_goal_result(self, seq: int, location_name: str, status: int, err) -> None:
        with self._lock:
            if self._shutting_down:
                return
        if err is not None:
            self._finish_goal(
                seq, False, GoalStatus.STATUS_ABORTED, f'Nav2 result exception: {err}'
            )
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._finish_goal(seq, True, status, f'Reached {location_name}')
        elif status == GoalStatus.STATUS_CANCELED:
            self._finish_goal(
                seq, False, status, f'Navigation to {location_name} canceled'
            )
        else:
            self._finish_goal(
                seq,
                False,
                status,
                f'Navigation to {location_name} failed (status={status})',
            )

    def _finish_goal(
        self,
        seq: int,
        success: bool,
        status: int,
        message: str,
    ) -> None:
        queued = None
        on_done = None
        was_cancel_failed = False

        with self._lock:
            if self._shutting_down or seq != self._in_flight_seq:
                return
            was_canceled = self._cancel_requested or self._canceling
            was_cancel_failed = self._cancel_failed
            if not was_canceled and not was_cancel_failed:
                on_done = self._active_on_done
            if was_canceled:
                self._invalidate_cancel_watchdog_locked()

            self._in_flight_seq = None
            self._active_goal_handle = None
            self._active_on_done = None
            self._canceling = False
            self._cancel_requested = False
            self._canceling_seq = None
            self._cancel_retry_count = 0

            if was_cancel_failed:
                self._queued_goal = None
            elif self._queued_goal is not None:
                queued = self._queued_goal
                self._queued_goal = None
                q_seq, q_loc, q_cb = queued
                self._in_flight_seq = q_seq
                self._active_on_done = q_cb

        if was_cancel_failed:
            self._safe_log(
                'warn',
                f'Late Nav2 cancel result received for seq={seq} (status={status}) '
                'after watchdog failure; ignoring safely without dispatching recovery.',
            )
            return

        if on_done is not None:
            on_done(success, status, message)

        if queued is not None:
            q_seq, q_loc, _ = queued
            self._dispatch_goal(q_seq, q_loc)
