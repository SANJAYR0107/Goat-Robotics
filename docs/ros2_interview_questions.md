# ROS 2 Technical Interview Questions & Answers (Project-Specific)

Based directly on the implemented **Restaurant Butler Robot** (`butler_interfaces`, `butler_description`, `butler_gazebo`, `butler_navigation`, `butler_core`, `butler_tools`, `butler_bringup`).

---

### 1. ROS 2 Architecture & Packages
**Q1. Why did you split the project into seven packages instead of a single monolithic package?**  
Separating interfaces (`butler_interfaces`), hardware/URDF (`butler_description`), simulation (`butler_gazebo`), navigation (`butler_navigation`), task logic (`butler_core`), operator CLIs (`butler_tools`), and composition (`butler_bringup`) isolates CMake `rosidl` message generation from pure Python `ament_python` nodes (`butler_core`, `butler_tools`) and lets each layer launch independently (`display.launch.py`, `sim.launch.py`, `navigation.launch.py`, `restaurant_butler.launch.py`).

**Q2. Why is `butler_interfaces` an `ament_cmake` package when `butler_core` and `butler_tools` are `ament_python`?**  
ROS 2 Humble `rosidl_generate_interfaces()` requires CMake (`ament_cmake` + `rosidl_default_generators`) to compile `.msg`, `.srv`, and `.action` IDL files into C, C++, and Python (`rosidl_generator_py`) bindings. Once built, Python nodes import `butler_interfaces.msg`, `.srv`, and `.action` natively.

---

### 2. Nodes, Topics, Services, Actions & DDS
**Q3. Why did you model `/butler/deliver_order` as a ROS 2 Action instead of a Service?**  
A delivery spans multiple Nav2 legs and confirmation waits (30–150+ seconds). A Service blocks or times out without progress updates and cannot be preempted cleanly, whereas `DeliverOrder.action` provides asynchronous goal acceptance (`GoalResponse.ACCEPT`/`REJECT`), live `OrderStatus` feedback on every state transition, action-level cancellation (`CancelResponse`), and structured `DeliverOrder.Result`.

**Q4. Why are confirmations and table cancellations exposed as Services (`/butler/confirm`, `/butler/cancel`) rather than Topics?**  
Operators need immediate acknowledgment (`accepted=True/False`, `message`) so they know if a confirmation matched the current waiting stop or if a cancellation request was valid (e.g., rejecting cancellation of an already-delivered table). Topics are fire-and-forget and give no synchronous validation response.

**Q5. How is QoS configured across topics like `/scan`, `/map`, and `/butler/status`?**  
Gazebo's `libgazebo_ros_ray_sensor.so` publishes `/scan` using sensor-data best-effort QoS (`qos_profile_sensor_data` in Python subscribers, matching Nav2's `amcl` and costmaps). `map_server` publishes `/map` with `Transient Local` durability (`map_subscribe_transient_local: True` in `nav2_params.yaml`) so late-joining nodes like `global_costmap` and RViz2 receive the map immediately. `/butler/status` uses reliable QoS (`depth=10`) at `2 Hz` plus immediate event-driven updates.

**Q6. What happens at the DDS middleware level in ROS 2 Humble here?**  
This workspace runs on `rmw_fastrtps_cpp` (Fast DDS). Discovery matches publishers/subscribers/services/actions automatically without a ROS 1 `roscore` master, and `use_sim_time:=true` synchronizes timers and TF lookups across all nodes via `/clock` published by `gazebo_ros`.

---

### 3. URDF, Xacro & Gazebo Classic 11
**Q7. How did you prevent the butler's serving trays and column from blocking the 360° 2D LiDAR in Gazebo?**  
In `butler_robot.urdf.xacro`, `laser_link` sits at `z = 0.12 m` above `base_link` (`0.18 m` above ground). `column_link` spans `z = 0.14–0.56 m` visually, while its `<collision>` cylinder starts at `z = 0.32 m` above ground (`0.18–0.42 m` relative to `column_link`). Because Gazebo's ray sensor intersects `<collision>` geometry, the 360° scan at `z = 0.18 m` has zero self-occlusion while upper trays retain collision shapes.

**Q8. How did you ensure dining tables appear accurately in the 2D LiDAR scan and static map?**  
In `models/dining_table/model.sdf`, each table includes four corner legs plus a `0.74 × 0.74 m` lower shelf centered at `z = 0.18 m`—the exact height of `laser_link`. Without that shelf or wide base, a 2D LiDAR would only detect thin leg points and miss the full `0.85 × 0.85 m` tabletop boundary.

**Q9. How are drive wheels and caster wheels tuned in Gazebo Classic 11?**  
In `gazebo_plugins.xacro`, `left_wheel_link` and `right_wheel_link` use `<mu1>1.0</mu1>` and `<mu2>1.0</mu2>` with stiff contact parameters (`kp=1e6`, `kd=100`) for zero-slip differential drive, whereas `front_caster_link` and `rear_caster_link` spheres use `<mu1>0.001</mu1>` and `<mu2>0.001</mu2>` so passive casters slide laterally during in-place rotations without fighting wheel torque.

**Q10. Why does `sim.launch.py` set `GAZEBO_MODEL_DATABASE_URI=""`?**  
By default Gazebo Classic 11 attempts network queries to `models.gazebosim.org` when resolving `<include><uri>model://...</uri></include>` tags, which stalled `gz sdf -p` for over 4 minutes in offline/sandboxed checks. Setting `GAZEBO_MODEL_DATABASE_URI=""` and appending `butler_gazebo/models` to `GAZEBO_MODEL_PATH` restricts lookups to local models so Gazebo spawns in seconds.

---

### 4. RViz2, Differential Drive, TF & Odometry
**Q11. Why is `publish_wheel_tf` set to `false` in `libgazebo_ros_diff_drive.so`?**  
`butler_joint_state_publisher` (`libgazebo_ros_joint_state_publisher.so`) publishes `/joint_states` at `50 Hz`, and `robot_state_publisher` computes and broadcasts the wheel link TFs. Keeping `publish_wheel_tf=false` avoids two nodes publishing conflicting transforms for `left_wheel_link` and `right_wheel_link`.

**Q12. What is the exact kinematic configuration of `butler_diff_drive`?**  
In `butler_robot.urdf.xacro` and `gazebo_plugins.xacro`, `wheel_separation = 0.36 m` (`y = ±0.18 m`), `wheel_diameter = 0.12 m` (`wheel_radius = 0.06 m`), `max_wheel_torque = 20.0 N·m`, and `max_wheel_acceleration = 1.5 rad/s²`. It subscribes to `/cmd_vel`, publishes `/odom` at `50 Hz`, and publishes the `odom -> base_footprint` TF.

**Q13. Why is `base_footprint` used as `robot_base_frame` across AMCL, Nav2 costmaps, and `bt_navigator`?**  
`base_footprint` sits on the ground plane (`z = 0.0`), matching 2D planar navigation and `libgazebo_ros_diff_drive.so`'s `<robot_base_frame>base_footprint</robot_base_frame>`. `base_link` is rigidly offset by `+0.06 m` (`wheel_radius`) above it via `base_joint`.

**Q14. What displays are configured in `butler_navigation/rviz/nav2.rviz`?**  
Fixed frame `map`, displaying `Grid`, `RobotModel` (`/robot_description`), `TF`, `Map` (`/map`), `LaserScan` (`/scan`), `Global Costmap` (`/global_costmap/costmap`), `Local Costmap` (`/local_costmap/costmap`), `Global Plan` (`/plan`), `Local Plan` (`/local_plan`), `AMCL Particle Cloud` (`/particle_cloud`), plus `2D Pose Estimate`, `Nav2 Goal`, and the `Navigation 2` panel.

---

### 5. Nav2, AMCL, Costmaps, Behavior Trees & Recovery
**Q15. How does AMCL initialize localization without manual RViz clicks at startup?**  
In `nav2_params.yaml`, `amcl` sets `set_initial_pose: true` with `initial_pose: {x: -4.50, y: -3.60, z: 0.0, yaw: 0.0}`, matching the robot's exact spawn pose in `sim.launch.py`. AMCL immediately broadcasts `map -> odom` and converges its `500–2000` particles using `/scan`.

**Q16. How were `restaurant_map.pgm` and `restaurant_map.yaml` matched to `restaurant.world`?**  
The `260 × 220` grid (`resolution: 0.05 m/px`, `origin: [-6.5, -5.5, 0.0]`) was generated directly from `restaurant.world` obstacle bounding boxes at the `z = 0.18 m` LiDAR height (`0` = occupied walls/counters/tables/planters/pylon, `254` = interior free space, `128` = exterior unknown so `occupied_thresh=0.65` and `free_thresh=0.25` classify unknown cells cleanly).

**Q17. What planners, controllers, and costmap radii are configured in `nav2_params.yaml`?**  
Global planning uses `nav2_navfn_planner/NavfnPlanner` (`use_astar: true`, `allow_unknown: false`). Local control uses `dwb_core::DWBLocalPlanner` (`max_vel_x: 0.35`, `max_vel_theta: 1.2`, `xy_goal_tolerance: 0.18 m`, `yaw_goal_tolerance: 0.20 rad`) routed through `velocity_smoother` (`/cmd_vel_nav -> /cmd_vel`). Both `local_costmap` (`4 × 4 m` rolling window in `odom`) and `global_costmap` (`map`) set `robot_radius: 0.24 m` (vs `0.22 m` chassis) and `inflation_radius: 0.42 m`, keeping the robot clear of obstacles while fitting through `1.5–1.6 m` kitchen doorways.

**Q18. How does dynamic obstacle avoidance work in Phase 3 and Phase 5 tests?**  
Both `local_costmap` and `global_costmap` enable `nav2_costmap_2d::ObstacleLayer` subscribing to `/scan` (`marking: True`, `clearing: True`, `obstacle_max_range: 5.0 m`). When an unmapped obstacle (`dynamic_test_box`) is spawned at `(-2.6, -3.2)`, `/scan` marks it in real time, triggering `bt_navigator`'s replanning tree (`navigate_to_pose_w_replanning_and_recovery`) so NavFn and DWB steer smoothly around it.

**Q19. What recovery behaviors are configured if the robot gets stuck?**  
`behavior_server` loads `nav2_behaviors/Spin`, `BackUp`, `DriveOnHeading`, and `Wait`. `bt_navigator` runs Nav2's default recovery BT alongside `SimpleProgressChecker` (`required_movement_radius: 0.35 m`, `movement_time_allowance: 12.0 s`), clearing costmaps, backing up, or spinning if progress stalls.

**Q20. Why does `navigation.launch.py` expose `use_gazebo` and `use_composition:=False`?**  
Setting `use_gazebo:=false` lets Nav2 attach to an already-running Gazebo instance without launching duplicate `gzserver`/`gzclient` processes. `use_composition:=False` keeps `amcl`, `map_server`, `controller_server`, `planner_server`, `bt_navigator`, etc., as separate observable ROS 2 nodes for lifecycle inspection.

---

### 6. Python State Machine, Async Clients, Executors, Timers & Cancellation
**Q21. Why does `ButlerNode` use `MultiThreadedExecutor` with `ReentrantCallbackGroup`?**  
In `_execute_order`, the action server's worker thread waits on `_order_done_event` without spinning inside a callback. With `MultiThreadedExecutor(num_threads=4)` and a shared `ReentrantCallbackGroup`, Nav2 action responses/results, `/butler/confirm` service requests, `/butler/cancel` service requests, ROS confirmation timers, and the 2 Hz `/butler/status` publisher all execute concurrently without deadlocking.

**Q22. How does `ButlerStateMachine` enforce thread safety across concurrent callbacks?**  
All state transitions (`_state`, `_current_target`, `_active_nav_seq`) and `OrderManager` mutations occur inside `with self._lock:` (`threading.RLock`), while external I/O (`_send_nav`, `_confirm.begin_wait`, `_nav.cancel_active_goal`, `_finish_order`) is invoked outside or after computing local transition variables so callbacks cannot deadlock.

**Q23. How do you prevent stale Nav2 callbacks from corrupting state after a cancellation?**  
`ButlerStateMachine` increments `_active_nav_seq` on every transition (`_next_nav_seq_locked()`). Any `_on_nav_done(nav_seq, ...)` whose `nav_seq != self._active_nav_seq` is immediately discarded. `NavigationClient` additionally maintains its own `_goal_seq` and `_in_flight_seq` guard.

**Q24. What race condition did you discover with Nav2 cancellation, and how does `NavigationClient` solve it?**  
During live testing of Scenario 4, calling `cancel_goal_async()` on the active `kitchen` goal and immediately calling `send_goal_async()` for `home` caused Nav2 `bt_navigator` to abort the new `home` goal `54 ms` later while the prior goal was still canceling. `NavigationClient` fixes this by setting `_canceling = True` in `cancel_active_goal()` and storing the replacement goal in `_queued_goal`, dispatching it inside `_finish_goal()` only after Nav2 finishes canceling the old goal.

**Q25. How are confirmation timeouts implemented so they respect Gazebo simulation speed?**  
`ConfirmationManager` uses `self._node.create_timer(timeout_sec, self._timer_cb)`—which follows `/clock` when `use_sim_time:=true`—and computes `remaining_wait_sec` from `self._node.get_clock().now().nanoseconds` (falling back to `time.monotonic()` in unit tests without a running ROS clock).

**Q26. How do you prevent duplicate confirmation calls or timer/service races?**  
`ConfirmationManager` guards `_active` with an `RLock`. Whichever wins first—`handle_confirm()` or `_timer_cb()`—atomically sets `_active = False`, cancels and destroys the ROS timer, and clears callbacks under the lock before invoking the state machine callback. Any second call sees `_active == False` and returns `accepted=False`.

**Q27. How does `ButlerStateMachine` guarantee food-handling Rules C, D, E, and F?**  
`OrderManager` keeps `_carrying_food = False` until `mark_kitchen_confirmed()` is called. Any pre-pickup timeout (Rule C) or pre-pickup cancel (Rule E) transitions directly to `RETURNING_HOME`. Once food is picked up (`_carrying_food = True`), any table timeout (Rule D), post-pickup cancel (Rule F), or table nav failure sets `_needs_kitchen_return = True`, forcing `has_undelivered_food()` to route through `RETURNING_TO_KITCHEN` before `RETURNING_HOME`.

**Q28. How does partial cancellation in Scenario 7 work without interrupting an active leg?**  
When `CancelTables(['table_2'])` arrives while the robot is driving to `table_1`, `OrderManager.cancel_tables(['table_2'])` sees `table_2 != _current_table`, moves `table_2` from `_pending` to `_cancelled`, and returns `active_target_cancelled=False`. The robot finishes `table_1`, skips `table_2`, serves `table_3`, and—because `table_2`/`table_3` items remain on the tray—visits `kitchen` to unload before `home`.

**Q29. How does `ButlerNode` handle ROS Action `CancelGoal` vs `/butler/cancel` service cleanly?**  
In ROS 2 Humble `rclpy`, calling `goal_handle.canceled()` is illegal (`RuntimeError`) unless `goal_handle.is_cancel_requested` is `True`. So `_execute_order` calls `goal_handle.canceled()` only when canceled via the action protocol; when canceled via `/butler/cancel`, it calls `goal_handle.succeed()` while setting `result.success = False` and `result.final_state = STATE_CANCELLED (8)` so clients still receive the full structured `DeliverOrder.Result`.

**Q30. Why does `OrderManager.validate_tables()` reject concurrent orders and duplicate/unknown tables?**  
`_goal_callback` checks `self._state_machine.is_idle()` and `validate_tables(goal_request.table_ids)` against table keys derived from `locations.yaml` (`table_1`, `table_2`, `table_3`, excluding `home` and `kitchen`). Rejecting invalid or concurrent goals upfront at `GoalResponse.REJECT` prevents tray/state conflicts and invalid navigation targets.
