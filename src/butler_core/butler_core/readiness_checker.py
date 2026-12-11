"""Non-blocking simulation, TF, topic, and Nav2 lifecycle readiness monitor."""

import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from gazebo_msgs.srv import GetModelList
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as ClockMsg
import tf2_ros

DEFAULT_LIFECYCLE_NODES = (
    'map_server',
    'amcl',
    'controller_server',
    'planner_server',
    'behavior_server',
    'bt_navigator',
)

VALID_READINESS_MODES = ('auto', 'full', 'action_only', 'disabled')


def validate_readiness_mode(mode: str) -> str:
    norm = mode.strip().lower()
    if norm not in VALID_READINESS_MODES:
        raise ValueError(
            f'Unsupported readiness_mode "{mode}"; expected one of {VALID_READINESS_MODES}.'
        )
    return norm


class NavReadinessMonitor:
    """Continuously verifies Gazebo, robot spawn, /clock, /odom, TF, and Nav2 lifecycle state."""

    def __init__(
        self,
        node,
        nav_client,
        mode: str = 'auto',
        use_sim_time: bool = True,
        robot_entity_name: str = 'butler_robot',
        required_lifecycle_nodes: Sequence[str] = DEFAULT_LIFECYCLE_NODES,
        topic_stale_sec: float = 5.0,
        callback_group=None,
        on_ready_change: Optional[Callable[[bool, List[str]], None]] = None,
    ):
        self._node = node
        self._nav_client = nav_client
        self._configured_mode = validate_readiness_mode(mode)
        self._use_sim_time = bool(use_sim_time)
        self._robot_entity_name = robot_entity_name.strip() or 'butler_robot'
        self._required_lifecycle = tuple(required_lifecycle_nodes)
        self._topic_stale_sec = max(1.0, float(topic_stale_sec))
        self._cb_group = callback_group
        self._on_ready_change = on_ready_change

        self._lock = threading.RLock()
        self._stopped = False
        self._last_ready_state: Optional[bool] = None

        self._clock_count = 0
        self._last_clock_wall = 0.0
        self._odom_count = 0
        self._last_odom_wall = 0.0

        self._model_list_ok = False
        self._model_names: List[str] = []
        self._model_req_since = 0.0

        self._lifecycle_states: Dict[str, Tuple[int, str, float]] = {}
        self._lc_req_since: Dict[str, float] = {}

        self._model_cli = None
        self._lc_clients: Dict[str, object] = {}
        self._tf_buffer = None
        self._tf_listener = None
        self._poll_clock = None
        self._poll_timer = None
        self._clock_sub = None
        self._odom_sub = None

        if self.resolved_mode() == 'full':
            self._init_full_monitors()

    def resolved_mode(self) -> str:
        if self._configured_mode == 'auto':
            return 'full' if self._use_sim_time else 'action_only'
        return self._configured_mode

    def _init_full_monitors(self) -> None:
        clock_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._clock_sub = self._node.create_subscription(
            ClockMsg,
            '/clock',
            self._on_clock,
            clock_qos,
            callback_group=self._cb_group,
        )
        self._odom_sub = self._node.create_subscription(
            Odometry,
            '/odom',
            self._on_odom,
            10,
            callback_group=self._cb_group,
        )
        self._model_cli = self._node.create_client(
            GetModelList, '/get_model_list', callback_group=self._cb_group
        )
        for lc_name in self._required_lifecycle:
            self._lc_clients[lc_name] = self._node.create_client(
                GetState, f'/{lc_name}/get_state', callback_group=self._cb_group
            )

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self._node)

        self._poll_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._poll_timer = self._node.create_timer(
            0.5,
            self._poll_once,
            callback_group=self._cb_group,
            clock=self._poll_clock,
        )
        self._poll_once()

    def _on_clock(self, msg: ClockMsg) -> None:
        del msg
        with self._lock:
            self._clock_count += 1
            self._last_clock_wall = time.monotonic()

    def _on_odom(self, msg: Odometry) -> None:
        del msg
        with self._lock:
            self._odom_count += 1
            self._last_odom_wall = time.monotonic()

    def _poll_once(self) -> None:
        with self._lock:
            if self._stopped or self.resolved_mode() != 'full':
                return
            now = time.monotonic()

            # Async Gazebo spawn check (/get_model_list)
            if self._model_cli is not None and self._model_cli.service_is_ready():
                if self._model_req_since == 0.0 or (now - self._model_req_since) > 3.0:
                    self._model_req_since = now
                    fut = self._model_cli.call_async(GetModelList.Request())
                    fut.add_done_callback(self._on_model_list_done)

            # Async Nav2 lifecycle GetState checks
            for lc_name, cli in self._lc_clients.items():
                if not cli.service_is_ready():
                    continue
                req_since = self._lc_req_since.get(lc_name, 0.0)
                if req_since == 0.0 or (now - req_since) > 3.0:
                    self._lc_req_since[lc_name] = now
                    fut = cli.call_async(GetState.Request())
                    fut.add_done_callback(
                        lambda f, name=lc_name: self._on_lifecycle_state_done(name, f)
                    )

        self._notify_if_changed()

    def _on_model_list_done(self, future) -> None:
        with self._lock:
            self._model_req_since = 0.0
            try:
                res = future.result()
                if res is not None and res.success:
                    self._model_list_ok = True
                    self._model_names = list(res.model_names)
            except Exception:
                pass
        self._notify_if_changed()

    def _on_lifecycle_state_done(self, lc_name: str, future) -> None:
        with self._lock:
            self._lc_req_since[lc_name] = 0.0
            try:
                res = future.result()
                if res is not None:
                    self._lifecycle_states[lc_name] = (
                        int(res.current_state.id),
                        str(res.current_state.label),
                        time.monotonic(),
                    )
            except Exception:
                pass
        self._notify_if_changed()

    def _notify_if_changed(self) -> None:
        ready, reasons = self.check_ready()
        emit = False
        with self._lock:
            if self._last_ready_state != ready:
                self._last_ready_state = ready
                emit = True
        if emit and self._on_ready_change is not None and not self._stopped:
            try:
                self._on_ready_change(ready, reasons)
            except Exception:
                pass

    def _check_tf_ready(self) -> List[str]:
        if self._tf_buffer is None:
            return ['TF listener not initialized']
        missing: List[str] = []
        t0 = rclpy.time.Time()
        required_pairs = (
            ('odom', 'base_footprint'),
            ('base_footprint', 'laser_link'),
            ('map', 'base_footprint'),
        )
        for target_frame, source_frame in required_pairs:
            try:
                if not self._tf_buffer.can_transform(target_frame, source_frame, t0):
                    missing.append(f'TF "{target_frame}" -> "{source_frame}" unavailable')
            except Exception as exc:
                missing.append(f'TF "{target_frame}" -> "{source_frame}" error: {exc}')
        return missing

    def check_ready(self) -> Tuple[bool, List[str]]:
        mode = self.resolved_mode()
        if mode == 'disabled':
            return True, []

        reasons: List[str] = []
        if mode == 'action_only':
            if not self._nav_client.is_server_ready():
                reasons.append('/navigate_to_pose action server unavailable')
            return not reasons, reasons

        now = time.monotonic()
        with self._lock:
            node_names = set()
            try:
                node_names = {name for name, _ in self._node.get_node_names_and_namespaces()}
            except Exception:
                pass

            if 'gazebo' not in node_names:
                reasons.append('Gazebo /gazebo node is not running yet')

            if not self._model_list_ok:
                reasons.append('Gazebo /get_model_list not ready yet')
            elif self._robot_entity_name not in self._model_names:
                reasons.append(f'Robot "{self._robot_entity_name}" not spawned in Gazebo yet')

            if self._clock_count == 0:
                reasons.append('/clock has not published any message yet')
            elif (now - self._last_clock_wall) > self._topic_stale_sec:
                reasons.append('/clock stopped publishing')

            if self._odom_count == 0:
                reasons.append('/odom has not published any message yet')
            elif (now - self._last_odom_wall) > self._topic_stale_sec:
                reasons.append('/odom stopped publishing')

            if not self._nav_client.is_server_ready():
                reasons.append('/navigate_to_pose action server unavailable')

            inactive_lc = []
            for lc_name in self._required_lifecycle:
                state_info = self._lifecycle_states.get(lc_name)
                if state_info is None:
                    inactive_lc.append(f'{lc_name}(unknown)')
                elif state_info[0] != State.PRIMARY_STATE_ACTIVE:
                    inactive_lc.append(f'{lc_name}({state_info[1]})')
            if inactive_lc:
                reasons.append('Nav2 lifecycle not active: ' + ', '.join(inactive_lc))

            reasons.extend(self._check_tf_ready())

        return not reasons, reasons

    def shutdown(self) -> None:
        with self._lock:
            self._stopped = True
            if self._poll_timer is not None:
                try:
                    self._poll_timer.cancel()
                    self._node.destroy_timer(self._poll_timer)
                except Exception:
                    pass
                self._poll_timer = None
            if self._tf_buffer is not None:
                try:
                    self._tf_buffer.clear()
                except Exception:
                    pass
