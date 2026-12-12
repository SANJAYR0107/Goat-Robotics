"""Main ROS 2 node for the Restaurant Butler Robot task manager."""

import os
import threading
from typing import Optional

from ament_index_python.packages import get_package_share_directory
from butler_interfaces.action import DeliverOrder
from butler_interfaces.msg import OrderStatus
from butler_interfaces.srv import AddOrder, CancelTables, ConfirmStep
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from butler_core.butler_engine import validate_confirm_mode, validate_table_order_policy
from butler_core.confirmation_manager import ConfirmationManager
from butler_core.navigation_client import NavigationClient
from butler_core.order_manager import OrderManager
from butler_core.readiness_checker import NavReadinessMonitor, validate_readiness_mode
from butler_core.state_machine import ButlerStateMachine


class ButlerNode(Node):
    """Coordinates DeliverOrder action, ConfirmStep/CancelTables services, and /butler/status."""

    def __init__(self):
        super().__init__('butler_node')

        default_locations = os.path.join(
            get_package_share_directory('butler_navigation'),
            'config',
            'locations.yaml',
        )
        self.declare_parameter('locations_file', default_locations)
        self.declare_parameter('confirm_mode', 'manual')
        self.declare_parameter('readiness_mode', 'auto')
        self.declare_parameter('robot_entity_name', 'butler_robot')
        self.declare_parameter('readiness_topic_stale_sec', 5.0)
        self.declare_parameter('confirm_timeout_sec', 15.0)
        self.declare_parameter('kitchen_timeout_sec', 15.0)
        self.declare_parameter('table_timeout_sec', 15.0)
        self.declare_parameter('table_order_policy', 'shortest')
        self.declare_parameter('max_nav_retries', 1)
        self.declare_parameter('cancel_result_timeout_sec', 5.0)
        self.declare_parameter('status_publish_rate_hz', 2.0)

        locations_file = self.get_parameter('locations_file').get_parameter_value().string_value
        confirm_mode = validate_confirm_mode(
            self.get_parameter('confirm_mode').get_parameter_value().string_value
        )
        readiness_mode = validate_readiness_mode(
            self.get_parameter('readiness_mode').get_parameter_value().string_value
        )
        robot_entity_name = (
            self.get_parameter('robot_entity_name').get_parameter_value().string_value
        )
        readiness_topic_stale_sec = (
            self.get_parameter('readiness_topic_stale_sec').get_parameter_value().double_value
        )
        use_sim_time = self.get_parameter('use_sim_time').get_parameter_value().bool_value
        confirm_timeout_sec = (
            self.get_parameter('confirm_timeout_sec').get_parameter_value().double_value
        )
        kitchen_timeout_sec = (
            self.get_parameter('kitchen_timeout_sec').get_parameter_value().double_value
        )
        table_timeout_sec = (
            self.get_parameter('table_timeout_sec').get_parameter_value().double_value
        )
        table_order_policy = (
            self.get_parameter('table_order_policy').get_parameter_value().string_value
        )
        max_nav_retries = (
            self.get_parameter('max_nav_retries').get_parameter_value().integer_value
        )
        cancel_result_timeout_sec = (
            self.get_parameter('cancel_result_timeout_sec').get_parameter_value().double_value
        )
        status_rate = (
            self.get_parameter('status_publish_rate_hz').get_parameter_value().double_value
        )

        self._cb_group = ReentrantCallbackGroup()
        self._pub_lock = threading.Lock()
        self._shutting_down = False

        self._nav_client = NavigationClient(
            self,
            locations_file,
            callback_group=self._cb_group,
            cancel_result_timeout_sec=cancel_result_timeout_sec,
        )
        table_names = [
            name for name in self._nav_client.location_names() if name not in ('home', 'kitchen')
        ]
        self._order_manager = OrderManager(valid_tables=table_names)
        self._confirm_manager = ConfirmationManager(self, callback_group=self._cb_group)
        self._state_machine = ButlerStateMachine(
            node=self,
            order_manager=self._order_manager,
            confirmation_manager=self._confirm_manager,
            nav_client=self._nav_client,
            default_confirm_timeout_sec=confirm_timeout_sec,
            on_status_change=self._on_status_change,
            on_order_complete=self._on_order_complete,
            kitchen_timeout_sec=kitchen_timeout_sec,
            table_timeout_sec=table_timeout_sec,
            table_order_policy=table_order_policy,
            location_coords=self._nav_client.location_coords(),
            max_nav_retries=max_nav_retries,
            confirm_mode=confirm_mode,
        )
        self.add_on_set_parameters_callback(self._on_parameters_set)

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(OrderStatus, '/butler/status', status_qos)
        self._tray_status_pub = self.create_publisher(String, '/butler/tray_status', status_qos)
        self._add_order_srv = self.create_service(
            AddOrder,
            '/butler/add_order',
            self._handle_add_order_srv,
            callback_group=self._cb_group,
        )
        self._confirm_srv = self.create_service(
            ConfirmStep,
            '/butler/confirm',
            self._handle_confirm_srv,
            callback_group=self._cb_group,
        )
        self._cancel_srv = self.create_service(
            CancelTables,
            '/butler/cancel',
            self._handle_cancel_srv,
            callback_group=self._cb_group,
        )
        self._action_server = ActionServer(
            self,
            DeliverOrder,
            '/butler/deliver_order',
            execute_callback=self._execute_order,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )

        period = 1.0 / max(0.5, status_rate)
        self._status_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._status_timer = self.create_timer(
            period,
            self._publish_periodic_status,
            callback_group=self._cb_group,
            clock=self._status_clock,
        )

        self._order_lock = threading.Lock()
        self._active_goal_handle = None
        self._feedback_goal_handle = None
        self._order_done_event = threading.Event()
        self._order_result: Optional[DeliverOrder.Result] = None

        self._last_nav_ready: Optional[bool] = None
        self._readiness = NavReadinessMonitor(
            node=self,
            nav_client=self._nav_client,
            mode=readiness_mode,
            use_sim_time=use_sim_time,
            robot_entity_name=robot_entity_name,
            topic_stale_sec=readiness_topic_stale_sec,
            callback_group=self._cb_group,
            on_ready_change=self._on_readiness_changed,
        )
        self._state_machine.set_readiness_provider(self._readiness.check_ready)

        self._publish_periodic_status()

        eff_k = kitchen_timeout_sec if kitchen_timeout_sec > 0.0 else confirm_timeout_sec
        eff_t = table_timeout_sec if table_timeout_sec > 0.0 else confirm_timeout_sec
        self.get_logger().info(
            f'ButlerNode ready. Tables={table_names}, confirm_mode={confirm_mode}, '
            f'readiness_mode={self._readiness.resolved_mode()}, '
            f'kitchen_timeout={eff_k:.1f}s, table_timeout={eff_t:.1f}s, '
            f'cancel_timeout={cancel_result_timeout_sec:.1f}s, policy={table_order_policy}'
        )

    def _on_parameters_set(self, params) -> SetParametersResult:
        engine_updates = {}
        cancel_timeout = None
        try:
            for p in params:
                if p.name == 'confirm_mode':
                    engine_updates['confirm_mode'] = validate_confirm_mode(str(p.value))
                elif p.name == 'table_order_policy':
                    engine_updates['table_order_policy'] = validate_table_order_policy(
                        str(p.value)
                    )
                elif p.name == 'confirm_timeout_sec':
                    val = float(p.value)
                    if val <= 0.0:
                        raise ValueError('confirm_timeout_sec must be > 0.0.')
                    engine_updates['confirm_timeout_sec'] = val
                elif p.name == 'kitchen_timeout_sec':
                    engine_updates['kitchen_timeout_sec'] = float(p.value)
                elif p.name == 'table_timeout_sec':
                    engine_updates['table_timeout_sec'] = float(p.value)
                elif p.name == 'max_nav_retries':
                    val = int(p.value)
                    if val < 0:
                        raise ValueError('max_nav_retries must be >= 0.')
                    engine_updates['max_nav_retries'] = val
                elif p.name == 'cancel_result_timeout_sec':
                    val = float(p.value)
                    if val <= 0.0:
                        raise ValueError('cancel_result_timeout_sec must be > 0.0.')
                    cancel_timeout = val
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        if cancel_timeout is not None:
            self._nav_client.set_cancel_result_timeout(cancel_timeout)
        if engine_updates:
            self._state_machine.update_runtime_config(**engine_updates)
        return SetParametersResult(successful=True)

    def _on_readiness_changed(self, ready: bool, reasons) -> None:
        if self._shutting_down:
            return
        prev = getattr(self, '_last_nav_ready', None)
        self._last_nav_ready = ready
        try:
            if ready:
                self.get_logger().info(
                    'Simulation & Nav2 readiness verified (Gazebo, robot spawn, '
                    '/clock, /odom, TF, /navigate_to_pose, and lifecycle nodes active).'
                )
            elif prev is None:
                self.get_logger().info(
                    f'Waiting for simulation & Nav2 startup readiness: {"; ".join(reasons)}'
                )
            else:
                self.get_logger().warn(f'Navigation readiness lost: {"; ".join(reasons)}')
        except Exception:
            pass
        if not self._shutting_down and hasattr(self, '_status_pub') and hasattr(
            self, '_state_machine'
        ):
            try:
                self._publish_periodic_status()
            except Exception:
                pass

    def _goal_callback(self, goal_request: DeliverOrder.Goal) -> GoalResponse:
        if self._shutting_down:
            return GoalResponse.REJECT
        ready, reasons = self._readiness.check_ready()
        if not ready:
            msg = '; '.join(reasons)
            self.get_logger().warn(
                f'Rejecting DeliverOrder goal: simulation/Nav2 not ready yet ({msg}). '
                'Please retry after startup completes.'
            )
            try:
                self._publish_periodic_status()
            except Exception:
                pass
            return GoalResponse.REJECT
        with self._order_lock:
            if not self._state_machine.is_idle() or self._active_goal_handle is not None:
                self.get_logger().warn('Rejecting DeliverOrder goal: another order is active.')
                return GoalResponse.REJECT
            valid, _, msg = self._order_manager.validate_tables(goal_request.table_ids)
            if not valid:
                self.get_logger().warn(f'Rejecting invalid DeliverOrder goal: {msg}')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info('DeliverOrder action cancel requested.')
        self._state_machine.handle_cancel([])
        return CancelResponse.ACCEPT

    def _execute_order(self, goal_handle) -> DeliverOrder.Result:
        with self._order_lock:
            self._active_goal_handle = goal_handle
            self._feedback_goal_handle = goal_handle
            self._order_done_event.clear()
            self._order_result = None

        ok, msg = self._state_machine.start_order(
            list(goal_handle.request.table_ids),
            float(goal_handle.request.confirm_timeout_sec),
        )
        if not ok:
            result = DeliverOrder.Result()
            result.success = False
            result.final_state = OrderStatus.STATE_FAILED
            result.summary = msg
            goal_handle.abort()
            with self._order_lock:
                self._active_goal_handle = None
                self._feedback_goal_handle = None
            return result

        # Wait non-blockingly for the MultiThreadedExecutor callbacks to finish the order
        while rclpy.ok() and not self._order_done_event.wait(timeout=0.25):
            if goal_handle.is_cancel_requested:
                # Ensure cancellation was propagated if triggered externally
                if self._state_machine.state() not in (
                    OrderStatus.STATE_RETURNING_TO_KITCHEN,
                    OrderStatus.STATE_RETURNING_HOME,
                    OrderStatus.STATE_CANCELLED,
                    OrderStatus.STATE_COMPLETED,
                    OrderStatus.STATE_FAILED,
                    OrderStatus.STATE_IDLE,
                ):
                    self._state_machine.handle_cancel([])

        with self._order_lock:
            result = self._order_result or DeliverOrder.Result()
            self._active_goal_handle = None
            self._feedback_goal_handle = None

        if result.final_state == OrderStatus.STATE_FAILED:
            goal_handle.abort()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif result.final_state == OrderStatus.STATE_COMPLETED:
            goal_handle.succeed()
        elif result.final_state == OrderStatus.STATE_CANCELLED:
            # Cancelled via /butler/cancel service rather than action CancelGoal
            goal_handle.succeed()
        else:
            goal_handle.abort()

        return result

    def _handle_add_order_srv(
        self, request: AddOrder.Request, response: AddOrder.Response
    ):
        ready, reasons = self._readiness.check_ready()
        if not ready:
            response.accepted = False
            response.order_id = ''
            response.message = (
                f'Navigation not ready yet ({"; ".join(reasons)}). '
                'Wait for Gazebo, TF, /odom, and Nav2 lifecycle activation, then retry.'
            )
            return response
        accepted, order_id, message = self._state_machine.handle_add_order(
            request.table_id, request.order_id
        )
        response.accepted = accepted
        response.order_id = order_id
        response.message = message
        return response

    def _handle_confirm_srv(self, request: ConfirmStep.Request, response: ConfirmStep.Response):
        accepted, message = self._state_machine.handle_confirm(request.location, request.accept)
        response.accepted = accepted
        response.message = message
        return response

    def _handle_cancel_srv(self, request: CancelTables.Request, response: CancelTables.Response):
        accepted, cancelled, message = self._state_machine.handle_cancel(list(request.table_ids))
        response.accepted = accepted
        response.cancelled_tables = cancelled
        response.message = message
        return response

    def _publish_periodic_status(self) -> None:
        if self._shutting_down:
            return
        status_msg, tray_json = self._state_machine.build_status_and_tray_json()
        self._publish_status_and_feedback(status_msg, tray_json)

    def _on_status_change(self, status_msg: OrderStatus) -> None:
        if self._shutting_down:
            return
        tray_json = self._state_machine.build_tray_status_json()
        self._publish_status_and_feedback(status_msg, tray_json)

    def _publish_status_and_feedback(
        self, status_msg: OrderStatus, tray_json: Optional[str] = None
    ) -> None:
        if self._shutting_down:
            return
        if tray_json is None:
            tray_json = self._state_machine.build_tray_status_json()
        with self._pub_lock:
            if self._shutting_down:
                return
            try:
                self._status_pub.publish(status_msg)
                tray_msg = String()
                tray_msg.data = tray_json
                self._tray_status_pub.publish(tray_msg)
            except Exception:
                return
            gh = self._feedback_goal_handle
            if gh is not None and gh.is_active:
                try:
                    fb = DeliverOrder.Feedback()
                    fb.status = status_msg
                    gh.publish_feedback(fb)
                except Exception:
                    pass

    def _on_order_complete(self, success: bool, final_state: int, summary: str) -> None:
        if self._shutting_down:
            return
        snap = self._order_manager.snapshot()
        res = DeliverOrder.Result()
        res.success = success
        res.final_state = final_state
        res.delivered_tables = snap.delivered_tables
        res.cancelled_tables = snap.cancelled_tables
        res.timed_out_tables = snap.timed_out_tables
        res.summary = summary
        self._feedback_goal_handle = None
        self._order_result = res
        self._order_done_event.set()

    def destroy_node(self):
        with self._pub_lock:
            self._shutting_down = True
            self._feedback_goal_handle = None
        if getattr(self, '_status_timer', None) is not None:
            try:
                self._status_timer.cancel()
                self.destroy_timer(self._status_timer)
            except Exception:
                pass
            self._status_timer = None
        if getattr(self, '_readiness', None) is not None:
            self._readiness.shutdown()
        if getattr(self, '_state_machine', None) is not None:
            self._state_machine.shutdown()
        if getattr(self, '_order_done_event', None) is not None:
            self._order_done_event.set()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ButlerNode()
    executor = MultiThreadedExecutor(num_threads=4)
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
