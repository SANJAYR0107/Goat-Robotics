# Restaurant Butler Robot (ROS 2 Humble + Gazebo Classic 11 + Nav2)

An autonomous indoor restaurant delivery robot simulation built with **ROS 2 Humble**, **Gazebo Classic 11**, **Nav2**, and **Python (`rclpy`)**. The robot navigates between its **Home** charging station, the **Kitchen** pickup counter, and **three dining tables** (`table_1`, `table_2`, `table_3`) while enforcing food-handling safety rules, confirmation timeouts, and mid-route cancellations.

---

## Architecture Overview

The workspace contains seven modular ROS 2 packages under `src/`:

| Package | Build Type | Purpose |
| :--- | :--- | :--- |
| `butler_interfaces` | `ament_cmake` | Custom `OrderStatus.msg`, `DeliverOrder.action`, `AddOrder.srv`, `ConfirmStep.srv`, and `CancelTables.srv`. |
| `butler_description` | `ament_cmake` | Differential-drive URDF/Xacro (`butler_robot`), dual trays, 360° 2D LiDAR, Gazebo Classic 11 plugins, and RViz display config. |
| `butler_gazebo` | `ament_cmake` | `12 m × 10 m` indoor `restaurant.world` and reusable SDF models (`dining_table`, `kitchen_counter`, `home_station`, `planter_box`). |
| `butler_navigation` | `ament_python` | `260 × 220` occupancy grid (`restaurant_map`), `locations.yaml`, Nav2 parameters (AMCL, NavFn, DWB, costmaps), `navigation.launch.py`, and `nav2.rviz`. |
| `butler_core` | `ament_python` | Pure-Python `ButlerEngine` (`tray` invariant), serialized ROS `ButlerStateMachine`, `butler_node`, and `mock_nav_server`. |
| `butler_tools` | `ament_python` | Operator CLI utilities (`butler_order`, `butler_confirm`, `butler_cancel`, `butler_status`). |
| `butler_bringup` | `ament_cmake` | Unified single-command launch (`restaurant_butler.launch.py`) integrating simulation, Nav2, RViz2, and `butler_core`. |

For deeper technical details, see:
- [docs/architecture.md](docs/architecture.md)
- [docs/design_decisions.md](docs/design_decisions.md)
- [docs/ros2_interfaces.md](docs/ros2_interfaces.md)
- [docs/installation.md](docs/installation.md)
- [docs/test_report.md](docs/test_report.md)
- [docs/demo_script.md](docs/demo_script.md)

---

## Software Requirements

- **OS:** Ubuntu 22.04 LTS (Jammy)
- **ROS 2:** Humble Hawksbill
- **Simulator:** Gazebo Classic 11 (`gazebo 11.10.x`, `ros-humble-gazebo-ros-pkgs`)
- **Navigation:** Nav2 (`ros-humble-navigation2`, `ros-humble-nav2-bringup`)
- **Visualization:** RViz2 (`ros-humble-rviz2`)
- **Python:** 3.10 (`rclpy`, `PyYAML`, `setuptools`, `pytest`)

---

## Installation & Build

See [docs/installation.md](docs/installation.md) for system package prerequisites. To build the workspace:

```bash
cd /home/sanjay/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source /home/sanjay/ros2_ws/install/setup.bash
```

Run the complete pure-Python, state-machine, and fast mock-Nav2 test suite (runs all 7 scenarios + edge cases in <15s):
```bash
python3 -m pytest -v src/butler_core/test/
```

---

## Launch Instructions

Start the complete restaurant simulation, Nav2 stack, RViz2, and Butler task manager:
```bash
ros2 launch butler_bringup restaurant_butler.launch.py
```

Headless mode (no Gazebo GUI or RViz2):
```bash
ros2 launch butler_bringup restaurant_butler.launch.py gazebo_gui:=false use_rviz:=false
```

Custom timeouts or routing policy (`shortest` vs `received`):
```bash
ros2 launch butler_bringup restaurant_butler.launch.py kitchen_timeout_sec:=20.0 table_timeout_sec:=20.0 table_order_policy:=shortest
```

Fast mock-Nav2 mode (no Gazebo/Nav2 startup overhead):
```bash
ros2 launch butler_bringup restaurant_butler.launch.py use_mock_nav:=true mock_delay_sec:=0.15
```

Standalone component launches:
- Robot URDF in RViz2: `ros2 launch butler_description display.launch.py`
- Gazebo world only: `ros2 launch butler_gazebo sim.launch.py`
- Gazebo + Nav2 + RViz2 only: `ros2 launch butler_navigation navigation.launch.py`

---

## CLI Commands

```bash
# Submit single-table or multi-table orders
ros2 run butler_tools butler_order --tables table_1
ros2 run butler_tools butler_order --tables table_1 table_2 table_3 --timeout 20.0

# Confirm kitchen pickup or table delivery
ros2 run butler_tools butler_confirm --location kitchen
ros2 run butler_tools butler_confirm --location table_1

# Cancel selected tables or the entire active order
ros2 run butler_tools butler_cancel --tables table_2
ros2 run butler_tools butler_cancel --all

# Check or stream current status
ros2 run butler_tools butler_status
ros2 run butler_tools butler_status --watch
```

---

## ROS 2 Interfaces

| Interface | Type | Kind | Description |
| :--- | :--- | :--- | :--- |
| `/butler/deliver_order` | `butler_interfaces/action/DeliverOrder` | Action Server | Executes single/multi-table orders with live `OrderStatus` feedback. |
| `/butler/add_order` | `butler_interfaces/srv/AddOrder` | Service | Adds orders mid-trip (joins pre-pickup batch or queues for next trip). |
| `/butler/confirm` | `butler_interfaces/srv/ConfirmStep` | Service | Confirms (or rejects) pickup at `kitchen` or delivery at `table_i`. |
| `/butler/cancel` | `butler_interfaces/srv/CancelTables` | Service | Cancels selected `table_ids` or full order (`table_ids: []`). |
| `/butler/status` | `butler_interfaces/msg/OrderStatus` | Topic | Current state, target, table lists, `carrying_food`, `remaining_wait_sec`. |
| `/butler/tray_status` | `std_msgs/msg/String` | Topic | JSON snapshot with `state`, `current_target`, `tray`, `tray_order_ids`, `queued_tables`. |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Action Client | Nav2 goal interface used by `butler_core`. |
| `/cmd_vel`, `/odom`, `/scan`, `/joint_states`, `/tf` | Standard ROS 2 | Topics | Differential-drive control, odometry, 360° LiDAR scan, wheel joints, transforms. |

---

## Seven Assessment Scenarios

1. **Single-Table Delivery:** `Home -> Kitchen (confirm) -> Table 1 (confirm) -> Home` (`COMPLETED`, `success=True`).
2. **Kitchen Confirmation Timeout:** `Home -> Kitchen -> timeout -> Home` (`FAILED`, `success=False`, no food picked up).
3. **Table Confirmation Timeout After Pickup:** `Home -> Kitchen (confirm) -> Table 2 -> timeout -> Kitchen (unload) -> Home` (`FAILED`, `success=False`).
4. **Cancellation Before Kitchen Pickup:** `Home -> Kitchen (cancel mid-route) -> Home` (`CANCELLED`, `success=False`).
5. **Cancellation After Kitchen Pickup:** `Home -> Kitchen (confirm) -> Table 1 (cancel mid-route) -> Kitchen (unload) -> Home` (`CANCELLED`, `success=False`).
6. **Multi-Table Delivery (All Confirmed):** `Home -> Kitchen (confirm) -> Table 1 (confirm) -> Table 2 (confirm) -> Table 3 (confirm) -> Home` (`COMPLETED`, `success=True`).
7. **Multi-Table Partial Cancellation & Timeout:** `Home -> Kitchen (confirm) -> cancel Table 2 mid-route -> Table 1 (confirm) -> Table 3 (timeout) -> Kitchen (unload) -> Home` (`COMPLETED`, `success=True`, `delivered=['table_1']`, `cancelled=['table_2']`, `timed_out=['table_3']`).

---

## Troubleshooting

- **Gazebo startup hangs downloading models:** `sim.launch.py` sets `GAZEBO_MODEL_DATABASE_URI=""` to disable online model DB lookups. If running `gzserver` manually, export `GAZEBO_MODEL_DATABASE_URI=""`.
- **Nav2 goal rejected or AMCL misaligned:** Ensure the robot spawns at Home `(-4.50, -3.60, yaw=0.0)` matching `amcl.initial_pose` in `butler_navigation/config/nav2_params.yaml`.
- **Two concurrent `DeliverOrder` goals rejected:** `butler_node` allows one `/butler/deliver_order` action goal at a time (`STATE_IDLE` required). Use `/butler/add_order` to batch/queue orders incrementally while busy.

## Known Limitations

- `/butler/add_order` mid-trip queueing lives in process memory (not persisted across node restarts).
- `shortest` routing optimizes planar Euclidean distance between poses in `locations.yaml` rather than dynamic Nav2 path length over runtime obstacles; dynamic obstacles are avoided locally and globally in real time via `/scan` costmap layers.
- Under WSLg XWayland, X11 root/window screen capture (`PIL.ImageGrab` / `QScreen.grabWindow`) returns blank RGB buffers for OpenGL windows; Gazebo visual evidence in `evidence/` was captured using Gazebo's `libgazebo_ros_camera.so` renderer.
