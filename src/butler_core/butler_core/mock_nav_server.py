"""Fast configurable mock Nav2 /navigate_to_pose action server for testing."""

import threading

from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class MockNavServer(Node):
    """Mock /navigate_to_pose action server completing goals after a configurable delay."""

    def __init__(
        self,
        arrival_delay_sec: float = 0.15,
        fail_count: int = 0,
        drop_cancel_count: int = 0,
    ):
        super().__init__('mock_nav_server')
        self.declare_parameter('arrival_delay_sec', float(arrival_delay_sec))
        self.declare_parameter('fail_count', int(fail_count))
        self.declare_parameter('drop_cancel_count', int(drop_cancel_count))

        self._delay_sec = max(
            0.01, self.get_parameter('arrival_delay_sec').get_parameter_value().double_value
        )
        self._fail_remaining = max(
            0, self.get_parameter('fail_count').get_parameter_value().integer_value
        )
        self._drop_cancel_remaining = max(
            0, self.get_parameter('drop_cancel_count').get_parameter_value().integer_value
        )

        self._lock = threading.Lock()
        self._active_cancel_events = {}
        self.received_poses = []
        self.add_on_set_parameters_callback(self._on_params)

        self._cb_group = ReentrantCallbackGroup()
        self._server = ActionServer(
            self,
            NavigateToPose,
            '/navigate_to_pose',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )
        self.get_logger().info(
            f'MockNavServer ready (arrival_delay_sec={self._delay_sec:.2f}s, '
            f'fail_count={self._fail_remaining})'
        )

    def set_fail_count(self, count: int) -> None:
        with self._lock:
            self._fail_remaining = max(0, int(count))

    def get_received_poses(self):
        with self._lock:
            return list(self.received_poses)

    def clear_received_poses(self) -> None:
        with self._lock:
            self.received_poses.clear()

    def _on_params(self, params):
        with self._lock:
            for p in params:
                if p.name == 'arrival_delay_sec':
                    self._delay_sec = max(0.01, float(p.value))
                elif p.name == 'fail_count':
                    self._fail_remaining = max(0, int(p.value))
                elif p.name == 'drop_cancel_count':
                    self._drop_cancel_remaining = max(0, int(p.value))
        return SetParametersResult(successful=True)

    def _goal_cb(self, goal_request):
        p = goal_request.pose.pose.position
        with self._lock:
            self.received_poses.append((float(p.x), float(p.y)))
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        with self._lock:
            if self._drop_cancel_remaining > 0:
                self._drop_cancel_remaining -= 1
                return CancelResponse.REJECT
            ev = self._active_cancel_events.get(bytes(goal_handle.goal_id.uuid))
            if ev is not None:
                ev.set()
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        goal_key = bytes(goal_handle.goal_id.uuid)
        cancel_ev = threading.Event()
        with self._lock:
            delay = self._delay_sec
            self._active_cancel_events[goal_key] = cancel_ev

        try:
            canceled = cancel_ev.wait(timeout=delay)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return NavigateToPose.Result()
            if canceled:
                goal_handle.abort()
                return NavigateToPose.Result()

            should_fail = False
            with self._lock:
                if self._fail_remaining > 0:
                    self._fail_remaining -= 1
                    should_fail = True

            if should_fail:
                goal_handle.abort()
            else:
                goal_handle.succeed()
            return NavigateToPose.Result()
        finally:
            with self._lock:
                self._active_cancel_events.pop(goal_key, None)


def main(args=None):
    rclpy.init(args=args)
    node = MockNavServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
