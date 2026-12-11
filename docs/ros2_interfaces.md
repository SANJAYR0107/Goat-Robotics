# ROS 2 Interfaces Reference

This document records the exact ROS 2 topics, services, actions, node responsibilities, TF tree, and CLI commands implemented across the seven packages in `/home/sanjay/ros2_ws`.

---

## 1. Topics & Message Types

| Topic | Message Type | Publisher / Subscriber | Purpose |
| :--- | :--- | :--- | :--- |
| `/butler/status` | `butler_interfaces/msg/OrderStatus` | Pub: `butler_node` (2 Hz + on transition) / Sub: `butler_status` | Live state machine, table lists, tray flag, wait timer, and detail string. |
| `/butler/tray_status` | `std_msgs/msg/String` | Pub: `butler_node` (2 Hz + on transition) | JSON payload with `state`, `state_name`, `current_target`, `tray`, `tray_order_ids`, `carrying_food`, `queued_tables`, `detail`. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Pub: `velocity_smoother` / Sub: `butler_diff_drive` | Smoothed planar velocity commands (`linear.x`, `angular.z`) to Gazebo wheels. |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | Pub: `controller_server` / Sub: `velocity_smoother` | Raw DWB local planner velocity commands before smoothing. |
| `/odom` | `nav_msgs/msg/Odometry` | Pub: `butler_diff_drive` (50 Hz) / Sub: `amcl`, `bt_navigator`, `velocity_smoother` | Wheel odometry in `odom` frame (`child_frame_id: base_footprint`). |
| `/scan` | `sensor_msgs/msg/LaserScan` | Pub: `gazebo_ros_laser_controller` (10 Hz) / Sub: `amcl`, `local_costmap`, `global_costmap` | 360-ray 2D LiDAR (`0.15–12.0 m`, `frame_id: laser_link`). |
| `/joint_states` | `sensor_msgs/msg/JointState` | Pub: `butler_joint_state_publisher` (50 Hz) / Sub: `robot_state_publisher` | Continuous joint angles for `left_wheel_joint` and `right_wheel_joint`. |
| `/robot_description` | `std_msgs/msg/String` | Pub: `robot_state_publisher` / Sub: `spawn_entity.py`, `rviz2` | Expanded URDF XML from `butler_robot.urdf.xacro`. |
| `/clock` | `rosgraph_msgs/msg/Clock` | Pub: `gzserver` (`libgazebo_ros_init.so`) / Sub: all `use_sim_time:=true` nodes | Simulation clock. |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Pub: `map_server` / Sub: `global_costmap`, `amcl`, `rviz2` | `260 × 220` static occupancy grid (`0.05 m/px`). |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Pub: `amcl` | Localized robot pose in `map` frame. |
| `/particle_cloud` | `nav2_msgs/msg/ParticleCloud` (or `geometry_msgs/msg/PoseArray` in RViz) | Pub: `amcl` / Sub: `rviz2` | AMCL localization particle distribution (`500–2000` particles). |
| `/plan`, `/local_plan` | `nav_msgs/msg/Path` | Pub: `planner_server`, `controller_server` / Sub: `rviz2` | NavFn global path and DWB local trajectory. |
| `/global_costmap/costmap`, `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Pub: `planner_server`, `controller_server` / Sub: `rviz2` | Inflated static + live `/scan` obstacle costmaps. |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Pub: `amcl`, `butler_diff_drive`, `robot_state_publisher` | Dynamic and static coordinate transforms. |

### `butler_interfaces/msg/OrderStatus` Fields
```text
# State constants
uint8 STATE_IDLE=0
uint8 STATE_GOING_TO_KITCHEN=1
uint8 STATE_WAITING_KITCHEN_CONFIRM=2
uint8 STATE_GOING_TO_TABLE=3
uint8 STATE_WAITING_TABLE_CONFIRM=4
uint8 STATE_RETURNING_TO_KITCHEN=5
uint8 STATE_RETURNING_HOME=6
uint8 STATE_COMPLETED=7
uint8 STATE_CANCELLED=8
uint8 STATE_FAILED=9

builtin_interfaces/Time stamp
uint8 state
string state_name
string current_target
string[] ordered_tables
string[] pending_tables
string[] delivered_tables
string[] cancelled_tables
string[] timed_out_tables
bool carrying_food
float32 remaining_wait_sec
string detail
```

---

## 2. Services

### `/butler/add_order` (`butler_interfaces/srv/AddOrder`)
Provided by `butler_node` (`ButlerStateMachine` + `ButlerEngine`).
- **Request:**
  - `string table_id`: Destination table (`table_1`, `table_2`, `table_3`).
  - `string order_id`: Optional unique caller order ID (empty auto-generates `order_<n>`).
- **Response:**
  - `bool accepted`: `true` if started immediately (`IDLE`), joined current pre-pickup batch, or queued for next trip.
  - `string order_id`: Assigned/validated order ID (empty on rejection).
  - `string message`: Batch/queue status or rejection reason (invalid table, duplicate `order_id`, or duplicate active table).

### `/butler/confirm` (`butler_interfaces/srv/ConfirmStep`)
Provided by `butler_node` (`ConfirmationManager`).
- **Request:**
  - `string location`: Expected stop name (`"kitchen"`, `"table_1"`, `"table_2"`, `"table_3"`), or empty `""` to confirm whichever stop is currently waiting.
  - `bool accept`: `true` confirms pickup/delivery; `false` explicitly rejects it.
- **Response:**
  - `bool accepted`: `true` if robot was actively waiting and location matched.
  - `string message`: Human-readable status or mismatch/idle explanation.

### `/butler/cancel` (`butler_interfaces/srv/CancelTables`)
Provided by `butler_node` (`OrderManager` + `ButlerStateMachine`).
- **Request:**
  - `string[] table_ids`: Specific table(s) to cancel (e.g. `["table_2"]`), or empty `[]` to cancel the complete active order.
- **Response:**
  - `bool accepted`: `true` if cancellation was valid and applied.
  - `string[] cancelled_tables`: List of newly cancelled table IDs.
  - `string message`: Outcome description.

---

## 3. Actions

### `/butler/deliver_order` (`butler_interfaces/action/DeliverOrder`)
Provided by `butler_node` (`ActionServer`).
- **Goal:**
  - `string[] table_ids`: Non-empty list of distinct table IDs (`table_1`, `table_2`, `table_3`).
  - `float32 confirm_timeout_sec`: Per-stop timeout override (`<= 0.0` uses node parameter `confirm_timeout_sec`, default `15.0 s`).
- **Result:**
  - `bool success`: `true` if `final_state == STATE_COMPLETED` (at least one table delivered without nav failure).
  - `uint8 final_state`: `STATE_COMPLETED (7)`, `STATE_CANCELLED (8)`, or `STATE_FAILED (9)`.
  - `string[] delivered_tables`: Confirmed delivered tables.
  - `string[] cancelled_tables`: Cancelled tables.
  - `string[] timed_out_tables`: Tables where confirmation timed out / was rejected / failed navigation.
  - `string summary`: Final execution summary.
- **Feedback:**
  - `butler_interfaces/OrderStatus status`: Real-time status snapshot emitted on every state transition and 2 Hz timer tick (`fb_msg.feedback.status` in `rclpy`).

### `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
Provided by Nav2 `bt_navigator`; consumed by `butler_core` (`NavigationClient`).
- **Goal:** `geometry_msgs/PoseStamped pose` in `map` frame resolved from `butler_navigation/config/locations.yaml` (`home`, `kitchen`, `table_1`, `table_2`, `table_3`).

---

## 4. Node Responsibilities

| Node | Package | Responsibility |
| :--- | :--- | :--- |
| `gzserver` / `gzclient` | `gazebo_ros` | Simulates `restaurant.world`, differential-drive physics, wheel joint states, and 2D LiDAR rays. |
| `robot_state_publisher` | `robot_state_publisher` | Publishes `/robot_description` and static/joint link TFs from `butler_robot.urdf.xacro`. |
| `map_server` | `nav2_map_server` | Serves `restaurant_map.yaml` / `restaurant_map.pgm` on `/map`. |
| `amcl` | `nav2_amcl` | Localizes `base_footprint` in `map` via `/scan` and publishes `map -> odom`. |
| `planner_server` | `nav2_planner` | Computes global paths (`NavfnPlanner`, A*) over `global_costmap`. |
| `controller_server` | `nav2_controller` | Computes local velocity commands (`DWBLocalPlanner`) over `local_costmap`. |
| `velocity_smoother` | `nav2_velocity_smoother` | Smooths `/cmd_vel_nav` -> `/cmd_vel` respecting acceleration limits. |
| `behavior_server` | `nav2_behaviors` | Provides `spin`, `backup`, `drive_on_heading`, and `wait` recovery actions. |
| `bt_navigator` | `nav2_bt_navigator` | Executes Behavior Tree for `/navigate_to_pose`. |
| `butler_node` | `butler_core` | Runs `ButlerEngine` inside `ButlerStateMachine`'s single FIFO event queue, `OrderManager`, `ConfirmationManager`, and `NavigationClient` using `MultiThreadedExecutor`. |
| `mock_nav_server` | `butler_core` | Optional fast mock `/navigate_to_pose` action server (`use_mock_nav:=true`) with configurable `arrival_delay_sec` and `fail_count`. |
| `rviz2` | `rviz2` | Visualizes map, robot, LiDAR, TF, costmaps, plans, and AMCL particles (`nav2.rviz`). |

---

## 5. TF Frame Tree

```text
map                                 (published by amcl)
 └── odom                           (published by libgazebo_ros_diff_drive.so)
      └── base_footprint            (z = 0.00 m ground projection)
           └── base_link            (fixed, z = +0.06 m = wheel_radius)
                ├── left_wheel_link   (continuous, y = +0.18 m)
                ├── right_wheel_link  (continuous, y = -0.18 m)
                ├── front_caster_link (fixed, x = +0.16 m, z = -0.03 m)
                ├── rear_caster_link  (fixed, x = -0.16 m, z = -0.03 m)
                ├── laser_link        (fixed, z = +0.12 m -> 0.18 m above floor)
                └── column_link       (fixed, z = +0.08 m)
                     ├── lower_tray_link (fixed, z = +0.22 m)
                     └── upper_tray_link (fixed, z = +0.42 m)
```

---

## 6. CLI Commands (`butler_tools` & Direct `ros2`)

```bash
# Submit order
ros2 run butler_tools butler_order --tables table_1
ros2 run butler_tools butler_order --tables table_1 table_2 table_3 --timeout 15.0

# Confirm pickup / delivery
ros2 run butler_tools butler_confirm --location kitchen
ros2 run butler_tools butler_confirm --location table_1
ros2 run butler_tools butler_confirm --reject

# Cancel table(s) or full order
ros2 run butler_tools butler_cancel --tables table_2
ros2 run butler_tools butler_cancel --all

# Inspect or watch status
ros2 run butler_tools butler_status
ros2 run butler_tools butler_status --watch

# Raw ros2 CLI equivalents
ros2 service call /butler/add_order butler_interfaces/srv/AddOrder "{table_id: 'table_1', order_id: 'ord_1'}"
ros2 topic echo /butler/tray_status
ros2 action send_goal /butler/deliver_order butler_interfaces/action/DeliverOrder "{table_ids: ['table_1'], confirm_timeout_sec: 15.0}" --feedback
ros2 service call /butler/confirm butler_interfaces/srv/ConfirmStep "{location: 'kitchen', accept: true}"
ros2 service call /butler/cancel butler_interfaces/srv/CancelTables "{table_ids: ['table_2']}"
ros2 topic echo /butler/status
```
