# 🤖 GOAT Robotics — Restaurant Butler Robot

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Nav2](https://img.shields.io/badge/Navigation-Nav2-1F6FEB)](https://navigation.ros.org/)
[![Gazebo Classic 11](https://img.shields.io/badge/Simulator-Gazebo_Classic_11-FF6F00)](https://classic.gazebosim.org/)
[![RViz2](https://img.shields.io/badge/Visualization-RViz2-008080)](https://docs.ros.org/en/humble/Tutorials/Intermediate/RViz/RViz-User-Guide/RViz-User-Guide.html)
[![Ubuntu 22.04](https://img.shields.io/badge/OS-Ubuntu_22.04_LTS-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
[![License Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](src/butler_core/package.xml)

An autonomous indoor restaurant delivery robot built with ROS 2 Humble, Nav2, Gazebo Classic 11, RViz2, and Python 3.10 that delivers orders safely from a kitchen counter to dining tables while enforcing confirmation, timeout, and cancellation rules.

---

## 📋 Table of Contents

- [What Is This Project?](#-what-is-this-project)
- [Key Features](#-key-features)
- [How the Robot Works](#-how-the-robot-works)
- [System Architecture](#-system-architecture)
- [Package Overview](#-package-overview)
- [Technology Stack](#-technology-stack)
- [Quick Start](#-quick-start)
- [Usage Guide](#-usage-guide)
- [The Seven Test Scenarios](#-the-seven-test-scenarios)
- [Screenshots](#-screenshots)
- [Testing](#-testing)
- [Troubleshooting](#-troubleshooting)
- [Known Limitations](#-known-limitations)
- [Future Improvements](#-future-improvements)
- [Documentation](#-documentation)
- [Author](#-author)

---

## 🧭 What Is This Project?

In real restaurants, moving from point A to point B is only half the job. A delivery robot must also handle kitchen delays, absent customers, and canceled orders without losing track of food.

This project simulates a complete mobile restaurant butler robot inside a `12 m × 10 m` restaurant built in **Gazebo Classic 11** (a 3D physics and sensor simulator). It uses **ROS 2 Humble** (middleware connecting robot software modules) and **Nav2** (the ROS 2 autonomous navigation stack) to move between a **Home** dock, a **Kitchen** counter, and three tables (`table_1`, `table_2`, `table_3`).

**Core Safety Rule:** **Undelivered food always returns to the kitchen before the robot goes home.** Every pickup, timeout, and cancellation obeys one shared `tray` state inside the decision engine, so the robot never returns to its home dock while still carrying unserved items.

---

## ✨ Key Features

| Feature | What It Does |
| :--- | :--- |
| **Custom Dual-Tray Robot** | Models `butler_robot` with differential drive wheels, casters, a `360°` 2D **LiDAR** (laser distance scanner), and two upper trays raised above the scan plane. |
| **Autonomous Nav2 Stack** | Localizes with **AMCL** (particle-filter map localization) on a `260 × 220` occupancy grid and navigates around walls, tables, and dynamic obstacles. |
| **Generic `tray` Rule Engine** | Pure-Python `ButlerEngine` (`0` ROS imports) tracks picked-up items in `tray`, driving all delivery, timeout, and return decisions without per-scenario hacks. |
| **Configurable Confirmation Policies** | Supports `manual`, `auto`, `kitchen_only`, and `table_only` modes plus separate YAML timeouts for kitchen and tables (`15.0 s` default). |
| **Preemptive Cancellation Watchdog** | Immediately cancels active Nav2 goals when an order or table is canceled, waits for cancel confirmation (`5.0 s` timeout with one retry), then routes safely. |
| **Mid-Trip Order Batching** | `/butler/add_order` adds new table requests into the active batch before kitchen pickup, or queues them automatically for the next trip. |
| **Shortest vs. FIFO Table Order** | `table_order_policy` visits tables either in shortest straight-line tour order (`"shortest"`) or order received (`"received"`). |
| **7-Check Startup Readiness Gate** | `NavReadinessMonitor` blocks orders until Gazebo, `butler_robot`, `/clock`, `/odom`, **TF** (coordinate frame tree), `/navigate_to_pose`, and 6 Nav2 lifecycle nodes are ready. |
| **Fast Mock Simulation Mode** | `use_mock_nav:=true` swaps Gazebo and Nav2 for `mock_nav_server`, letting all 7 scenarios run in seconds for automated tests. |

---

## 🔄 How the Robot Works

A single order triggers a clear sequence of ROS **actions** (long-running tasks with live progress feedback), **topics** (continuous data streams), and **services** (quick request/reply calls):

1. **Wait Ready at Home (`IDLE`):** The robot spawns at `home` (`x = -4.50, y = -3.60`) and publishes status on `/butler/status` and `/butler/tray_status`. It rejects orders until `NavReadinessMonitor` confirms simulation and Nav2 are ready.
2. **Drive to Kitchen (`GOING_TO_KITCHEN`):** On receiving a goal on `/butler/deliver_order`, the robot navigates to `kitchen` (`-3.40, 3.30`). Canceling before arrival sends it straight back `home`.
3. **Kitchen Confirmation (`WAITING_KITCHEN_CONFIRM`):** Unless auto-pickup is active (`auto` or `table_only`), the robot waits for confirmation via `/butler/confirm`. If confirmed, active tables enter `tray`. If it times out, `tray` stays empty and the robot returns directly `home`.
4. **Deliver to Tables (`GOING_TO_TABLE` -> `WAITING_TABLE_CONFIRM`):** The robot visits each pending table in order. Confirming delivery removes that table from `tray`. Timing out or canceling after pickup leaves that table on `tray` and moves on to remaining tables.
5. **Apply the Tray Rule (`RETURNING_TO_KITCHEN` or `RETURNING_HOME`):** When no pending tables remain, the robot checks `tray`. If `tray` is non-empty, it returns to `kitchen` to unload undelivered items first; otherwise it drives straight `home`.
6. **Reset and Queue Next Trip (`IDLE`):** Upon reaching `home`, the robot reports `COMPLETED`, `CANCELLED`, or `FAILED` (`carrying_food=False`) and automatically starts any queued mid-trip orders.

```mermaid
flowchart TD
    IDLE["IDLE at Home"] -->|"Order Accepted"| GTK["GOING_TO_KITCHEN"]
    GTK -->|"Cancel Before Pickup"| HOME["RETURNING_HOME"]
    GTK -->|"Arrived"| KCHK{"Auto Kitchen Pickup?"}
    KCHK -->|"Yes"| LOAD["Load Orders onto Tray"]
    KCHK -->|"No"| WKC["WAITING_KITCHEN_CONFIRM"]
    WKC -->|"Confirmed"| LOAD
    WKC -->|"Timeout / Cancel"| HOME
    LOAD --> GTT["GOING_TO_TABLE"]
    GTT -->|"Full Cancel En Route"| TRAY{"Tray Non-Empty?"}
    GTT -->|"Arrived"| TCHK{"Auto Table Deliver?"}
    TCHK -->|"Yes"| DONE["Remove Table from Tray"]
    TCHK -->|"No"| WTC["WAITING_TABLE_CONFIRM"]
    WTC -->|"Confirmed"| DONE
    WTC -->|"Timeout or Cancel (Stays on Tray)"| MORE{"More Tables?"}
    DONE --> MORE
    MORE -->|"Yes"| GTT
    MORE -->|"No"| TRAY
    TRAY -->|"Yes (Unload Food)"| RTK["RETURNING_TO_KITCHEN"]
    RTK --> HOME
    TRAY -->|"No (Tray Empty)"| HOME
    HOME -->|"Docked"| END["COMPLETED / CANCELLED / FAILED -> IDLE"]
```

---

## 🏗️ System Architecture

The workspace splits simulation, navigation, interfaces, core logic, and CLI tools into independent ROS **nodes** (separate running programs that talk over ROS 2 DDS):

- **Costmaps** keep safety buffers around static map walls and live `/scan` laser hits.
- **NavFn (`A*`)** computes global paths (`planner_server`), while **DWB** generates velocity commands (`controller_server`) smoothed into `/cmd_vel`.
- **Lifecycle nodes** (`map_server`, `amcl`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`) must reach the `active` state before navigation goals are sent.

```mermaid
flowchart LR
    CLI["butler_tools CLIs (order, confirm, cancel, status)"]
    IF["butler_interfaces (DeliverOrder, OrderStatus, Services)"]
    BN["butler_core: butler_node + NavReadinessMonitor"]
    SM["ButlerStateMachine + FIFO Queue"]
    ENG["ButlerEngine (Pure Python Tray Rules)"]
    NAV["butler_navigation (AMCL, Planner, Controller, BT Navigator)"]
    MOCK["mock_nav_server (Optional use_mock_nav:=true)"]
    GZ["butler_gazebo + butler_description (gzserver, diff_drive, ray_sensor)"]
    RV["RViz2 Visualization"]

    CLI -->|"Goal / Service / Topic"| IF
    IF -->|"ROS 2 DDS"| BN
    BN --> SM
    SM --> ENG
    BN -->|"/navigate_to_pose"| NAV
    BN -.->|"Mock Mode"| MOCK
    NAV -->|"/cmd_vel"| GZ
    GZ -->|"/odom, /scan, /clock, /tf"| NAV
    GZ -->|"/clock, /odom, /tf, /get_model_list"| BN
    NAV -->|"Map, Costmaps, Plans"| RV
    GZ -->|"RobotModel, LaserScan, TF"| RV
```

---

## 📦 Package Overview

The `src/` directory holds seven ROS 2 packages built with **colcon** (the ROS 2 workspace build tool). **URDF/Xacro** defines the robot links and joints in XML, while **SDF** defines Gazebo worlds and furniture models.

| Package | Build Type | Role & Key Files | Dependencies (`package.xml`) |
| :--- | :--- | :--- | :--- |
| **`butler_interfaces`** | `ament_cmake` | Custom ROS messages, services, and actions (`OrderStatus.msg`, `DeliverOrder.action`, `AddOrder.srv`, `ConfirmStep.srv`, `CancelTables.srv`). | `ament_cmake`, `rosidl_default_generators`, `builtin_interfaces`, `std_msgs`, `rosidl_default_runtime` |
| **`butler_description`** | `ament_cmake` | Dual-tray `butler_robot.urdf.xacro`, Gazebo diff-drive/LiDAR plugins (`gazebo_plugins.xacro`), `materials.xacro`, `display.launch.py`, `display.rviz`. | `ament_cmake`, `ament_index_python`, `gazebo_plugins`, `joint_state_publisher`, `joint_state_publisher_gui`, `launch`, `launch_ros`, `robot_state_publisher`, `rviz2`, `xacro` |
| **`butler_gazebo`** | `ament_cmake` | Indoor `restaurant.world`, `sim.launch.py` (spawns robot + WSLg display check), and SDF models (`dining_table`, `kitchen_counter`, `home_station`, `planter_box`). | `ament_cmake`, `ament_index_python`, `butler_description`, `gazebo_ros`, `launch`, `launch_ros`, `robot_state_publisher`, `xacro` |
| **`butler_navigation`** | `ament_python` | Static map (`restaurant_map.pgm`/`.yaml`), named goals (`locations.yaml`), `nav2_params.yaml`, `navigation.launch.py`, and `nav2.rviz`. | `ament_python`, `ament_index_python`, `butler_description`, `butler_gazebo`, `launch`, `launch_ros`, `nav2_*` (amcl, behaviors, bringup, bt_navigator, common, controller, lifecycle_manager, map_server, msgs, planner, smoother, velocity_smoother, waypoint_follower), `python3-yaml`, `rclpy`, `rviz2` |
| **`butler_core`** | `ament_python` | `butler_engine.py`, `state_machine.py`, `butler_node.py`, `readiness_checker.py`, `navigation_client.py`, `order_manager.py`, `confirmation_manager.py`, `mock_nav_server.py`, `butler_params.yaml`, and `test/`. | `ament_python`, `action_msgs`, `ament_index_python`, `butler_interfaces`, `butler_navigation`, `gazebo_msgs`, `geometry_msgs`, `lifecycle_msgs`, `nav2_msgs`, `nav_msgs`, `python3-yaml`, `rcl_interfaces`, `rclpy`, `rosgraph_msgs`, `std_msgs`, `tf2_ros` |
| **`butler_tools`** | `ament_python` | CLI tools (`butler_order`, `butler_confirm`, `butler_cancel`, `butler_status`) for operators and scenario testing. | `ament_python`, `butler_interfaces`, `rcl_interfaces`, `rclpy` |
| **`butler_bringup`** | `ament_cmake` | Top-level `restaurant_butler.launch.py` launching simulation (or mock Nav2), Nav2, RViz2, and `butler_node`. | `ament_cmake`, `ament_index_python`, `butler_core`, `butler_description`, `butler_gazebo`, `butler_navigation`, `butler_tools`, `launch`, `launch_ros` |

<details>
<summary>View full repository file tree (95 files)</summary>

```text
Goat-Robotics/
├── .gitignore
├── README.md
├── run_all_scenarios.sh
├── docs/
│   ├── ASSESSMENT_FINAL_VERIFICATION.md
│   ├── ASSESSMENT_REQUIREMENTS_TRACEABILITY.md
│   ├── GAZEBO_GUI_FIX.md
│   ├── SEVEN_SCENARIO_DEMO_GUIDE.md
│   ├── architecture.md
│   ├── assessment_checklist.md
│   ├── demo_script.md
│   ├── design_decisions.md
│   ├── installation.md
│   ├── ros2_interfaces.md
│   ├── ros2_interview_questions.md
│   └── test_report.md
├── evidence/
│   ├── 01_gazebo_restaurant_overview.png
│   ├── 03_robot_at_kitchen.png
│   ├── 04_robot_at_table_1.png
│   ├── 05_dynamic_obstacle_avoidance.png
│   └── regression_test.log
└── src/
    ├── butler_bringup/
    │   ├── CMakeLists.txt
    │   ├── README.md
    │   ├── package.xml
    │   └── launch/restaurant_butler.launch.py
    ├── butler_core/
    │   ├── package.xml
    │   ├── setup.cfg
    │   ├── setup.py
    │   ├── resource/butler_core
    │   ├── config/butler_params.yaml
    │   ├── butler_core/
    │   │   ├── __init__.py
    │   │   ├── butler_engine.py
    │   │   ├── butler_node.py
    │   │   ├── confirmation_manager.py
    │   │   ├── mock_nav_server.py
    │   │   ├── navigation_client.py
    │   │   ├── order_manager.py
    │   │   ├── readiness_checker.py
    │   │   └── state_machine.py
    │   └── test/
    │       ├── test_assessment_scenarios.py
    │       ├── test_butler_engine.py
    │       ├── test_phase2_batching.py
    │       ├── test_phase3_efficiency.py
    │       ├── test_phase4_robustness.py
    │       ├── test_phase5_fast_scenarios.py
    │       ├── test_phase6_cancel_watchdog.py
    │       ├── test_readiness_gate.py
    │       ├── test_state_machine.py
    │       └── test_status_clock_resilience.py
    ├── butler_description/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── launch/display.launch.py
    │   ├── rviz/display.rviz
    │   └── urdf/
    │       ├── butler_robot.urdf.xacro
    │       ├── gazebo_plugins.xacro
    │       └── materials.xacro
    ├── butler_gazebo/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── launch/sim.launch.py
    │   ├── worlds/restaurant.world
    │   └── models/
    │       ├── dining_table/{model.config,model.sdf}
    │       ├── home_station/{model.config,model.sdf}
    │       ├── kitchen_counter/{model.config,model.sdf}
    │       └── planter_box/{model.config,model.sdf}
    ├── butler_interfaces/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── action/DeliverOrder.action
    │   ├── msg/OrderStatus.msg
    │   └── srv/{AddOrder.srv,CancelTables.srv,ConfirmStep.srv}
    ├── butler_navigation/
    │   ├── package.xml
    │   ├── setup.cfg
    │   ├── setup.py
    │   ├── resource/butler_navigation
    │   ├── butler_navigation/__init__.py
    │   ├── config/{locations.yaml,nav2_params.yaml}
    │   ├── launch/navigation.launch.py
    │   ├── maps/{restaurant_map.pgm,restaurant_map.yaml}
    │   └── rviz/nav2.rviz
    └── butler_tools/
        ├── README.md
        ├── package.xml
        ├── setup.cfg
        ├── setup.py
        ├── resource/butler_tools
        └── butler_tools/{__init__.py,cancel_cli.py,confirm_cli.py,order_cli.py,status_cli.py}
```

</details>

---

## 🛠️ Technology Stack

| Component | Verified Version / Tool | Purpose in Project |
| :--- | :--- | :--- |
| **OS** | Ubuntu `22.04.5 LTS` (WSL2 compatible) | Linux host environment for ROS 2 and Gazebo |
| **Middleware** | ROS 2 Humble (`rclpy`, `rosidl`) | Inter-node topics, services, actions, and parameter updates |
| **Language** | Python `3.10.12` | Core decision engine, ROS state machine, launch files, and CLIs |
| **Navigation** | Nav2 `1.1.20` (AMCL, NavFn A*, DWB, Costmaps) | Localization, path planning, velocity control, and obstacle avoidance |
| **Simulator** | Gazebo Classic `11.10.2` (`gazebo_ros`) | Physics world, differential-drive plugin (`50 Hz`), 2D LiDAR rays (`10 Hz`) |
| **Visualization** | RViz2 (`display.rviz`, `nav2.rviz`) | Live display of robot model, `/scan`, map, costmaps, and paths |
| **Robot Model** | Custom `butler_robot` URDF/Xacro | Custom two-tray differential-drive butler robot (`butler_description`) |
| **Build & QA** | `colcon`, `pytest`, `ament_flake8`, `ament_xmllint` | Package compilation, automated scenario testing, linting, and XML checks |

---

## 🚀 Quick Start

Follow these steps on Ubuntu 22.04 to install dependencies, build the workspace, and run the simulation in under 5 minutes.

### 1. Prerequisites & System Packages

Install ROS 2 Humble, Gazebo Classic 11, Nav2, RViz2, and build/test tools:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-yaml \
  python3-pytest
```

### 2. Clone Repository Into Workspace

This repository already contains `src/` at its root, so clone directly into `~/ros2_ws`:

```bash
git clone https://github.com/SANJAYR0107/Goat-Robotics.git ~/ros2_ws
cd ~/ros2_ws
```

### 3. Resolve Dependencies, Build & Source

```bash
source /opt/ros/humble/setup.bash
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

*(Run `source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash` in every new terminal.)*

### 4. Launch the Simulation & Check Readiness

Start the full stack in **Terminal 1**:

```bash
ros2 launch butler_bringup restaurant_butler.launch.py
```

Wait until **Terminal 2** confirms Gazebo, spawn, `/clock`, `/odom`, TF, and Nav2 lifecycle nodes are active (`Nav Ready: True`):

```bash
ros2 run butler_tools butler_status --check
```

Send your first automatic delivery order:

```bash
ros2 run butler_tools butler_order --scenario 1 --wait-ready 20.0
```

---

## 🎮 Usage Guide

### Launch Options

| Mode | Command | Notes |
| :--- | :--- | :--- |
| **Full stack (GUI)** | `ros2 launch butler_bringup restaurant_butler.launch.py` | Starts Gazebo GUI, Nav2, RViz2, and `butler_node`. |
| **Headless mode** | `ros2 launch butler_bringup restaurant_butler.launch.py gazebo_gui:=false use_rviz:=false` | Runs physics and Nav2 without GUI windows. |
| **Software OpenGL** | `ros2 launch butler_bringup restaurant_butler.launch.py software_gl:=true` | Forces Mesa `LIBGL_ALWAYS_SOFTWARE=1` for GPU driver issues. |
| **Mock Nav2 mode** | `ros2 launch butler_bringup restaurant_butler.launch.py use_mock_nav:=true mock_delay_sec:=0.15` | Replaces Gazebo + Nav2 with `mock_nav_server` for fast tests. |
| **Custom timeouts/order** | `ros2 launch butler_bringup restaurant_butler.launch.py confirm_mode:=manual kitchen_timeout_sec:=20.0 table_timeout_sec:=20.0 table_order_policy:=shortest` | Overrides parameters from `butler_params.yaml`. |

### Standalone Component Launches

```bash
# 1) Preview butler_robot URDF and movable wheel joints in RViz2
ros2 launch butler_description display.launch.py

# 2) Launch Gazebo restaurant world and spawn butler_robot only
ros2 launch butler_gazebo sim.launch.py

# 3) Launch Gazebo + Nav2 + RViz2 without butler_node
ros2 launch butler_navigation navigation.launch.py
```

### Confirmation Policies (`confirm_mode`)

| Policy | Kitchen Stop | Table Stops | Best Used For |
| :--- | :--- | :--- | :--- |
| **`manual`** *(default)* | Waits for `butler_confirm` | Waits for `butler_confirm` | Interactive operator workflow & timeouts |
| **`auto`** | Auto pickup | Auto delivery | Scenarios `1` and `5` automatic runs |
| **`kitchen_only`** | Waits for `butler_confirm` | Auto delivery | Testing kitchen approval only |
| **`table_only`** | Auto pickup | Waits for `butler_confirm` | Multi-table table timeout/cancel demos (`6`, `7`) |

### Operator CLI Commands (`butler_tools`)

```bash
# Check full Gazebo/Nav2 readiness & WSLg/X11 GUI status, or stream live status
ros2 run butler_tools butler_status --check
ros2 run butler_tools butler_status --watch

# Submit orders (--tables is optional when --scenario is set; --timeout 0 uses node default 15s)
ros2 run butler_tools butler_order --tables table_1
ros2 run butler_tools butler_order --tables table_1 table_2 table_3 --confirm-mode manual --timeout 20.0
ros2 run butler_tools butler_order --scenario 6 --order-policy shortest --no-wait

# Confirm or reject pickup/delivery (empty --location confirms current waiting stop)
ros2 run butler_tools butler_confirm --location kitchen
ros2 run butler_tools butler_confirm --location table_1
ros2 run butler_tools butler_confirm --reject

# Cancel one or more tables mid-route, or cancel the whole active order
ros2 run butler_tools butler_cancel --tables table_2
ros2 run butler_tools butler_cancel --all
```

*(You can also add incremental orders while busy via ROS service: `ros2 service call /butler/add_order butler_interfaces/srv/AddOrder "{table_id: 'table_2', order_id: ''}"`.)*

---

## 🧪 The Seven Test Scenarios

`butler_order --scenario <id>` automatically configures the matching `confirm_mode` and default tables on `/butler_node`, then restores the previous parameter values when finished.

| Scenario | Behavior & Route | Command |
| :--- | :--- | :--- |
| **1 — Automatic Delivery** | `Home -> Kitchen (auto) -> Table 1 (auto) -> Home`; completes with `delivered=['table_1']`. | `ros2 run butler_tools butler_order --scenario 1` |
| **2(a) — General Timeout (Kitchen)** | `Home -> Kitchen -> wait timeout -> Home`; `tray` stays empty (`FAILED`, `delivered=[]`). | `ros2 run butler_tools butler_order --scenario 2a --timeout 8.0` |
| **2(b) — General Timeout (Table)** | `Home -> Kitchen (auto) -> Table 1 -> timeout -> Kitchen (unload) -> Home` (`FAILED`, `timed_out=['table_1']`). | `ros2 run butler_tools butler_order --scenario 2b --timeout 8.0` |
| **3(a) — Kitchen Timeout Only** | `Home -> Kitchen -> timeout -> Home`; table is never visited and `tray` remains empty. | `ros2 run butler_tools butler_order --scenario 3a --timeout 8.0` |
| **3(b) — Table Timeout After Pickup** | `Home -> Kitchen (confirm) -> Table 2 -> timeout -> Kitchen (unload) -> Home` (`FAILED`, `timed_out=['table_2']`). | `ros2 run butler_tools butler_order --scenario 3b --timeout 20.0` then run `butler_confirm --location kitchen` at kitchen |
| **4(a) — Cancel Going to Table** | Auto pickup at kitchen, preempt Nav2 mid-route to `table_1`, return via `Kitchen` to unload -> `Home` (`CANCELLED`). | `ros2 run butler_tools butler_order --scenario 4a` then run `butler_cancel --all` while `GOING_TO_TABLE` |
| **4(b) — Cancel Going to Kitchen** | Preempt Nav2 mid-route to `kitchen`, return directly `Home` with empty `tray` (`CANCELLED`). | `ros2 run butler_tools butler_order --scenario 4b` then run `butler_cancel --all` while `GOING_TO_KITCHEN` |
| **5 — Multiple Successful Orders** | `Home -> Kitchen -> Table 1 -> Table 2 -> Table 3 -> Home`; skips unnecessary kitchen revisit (`delivered=['table_1', 'table_2', 'table_3']`). | `ros2 run butler_tools butler_order --scenario 5` |
| **6 — One Table Timeout in Batch** | `table_1` times out (stays on `tray`), robot delivers `table_2` and `table_3`, unloads `table_1` at `Kitchen` -> `Home` (`timed_out=['table_1']`). | `ros2 run butler_tools butler_order --scenario 6 --timeout 15.0` then confirm `table_2` & `table_3` |
| **7 — Cancel Specific Table** | Cancel `table_2` mid-route -> skips `table_2`, delivers `table_1` and `table_3`, unloads `table_2` at `Kitchen` -> `Home` (`cancelled=['table_2']`). | `ros2 run butler_tools butler_order --scenario 7 --timeout 20.0` then cancel `table_2` & confirm `table_1`, `table_3` |

---

## 📸 Screenshots

All simulation captures below live in `evidence/` and were rendered from Gazebo Classic 11 during live runs:

| Restaurant Overview (`home_station`, Kitchen, Tables) | Butler Robot at Kitchen Counter |
| :---: | :---: |
| ![Gazebo restaurant overview](evidence/01_gazebo_restaurant_overview.png) | ![Butler robot at kitchen counter](evidence/03_robot_at_kitchen.png) |
| *`butler_robot` parked on its blue `home_station` dock pad with partition walls, kitchen counter, dining tables, divider, and corner planters.* | *`butler_robot` stopped inside the kitchen enclosure in front of `kitchen_counter`, showing its blue 2D LiDAR ring and dual trays.* |

| Delivery Arrival at Table 1 | Dynamic Obstacle Avoidance |
| :---: | :---: |
| ![Butler robot at dining table 1](evidence/04_robot_at_table_1.png) | ![Dynamic obstacle avoidance in Gazebo](evidence/05_dynamic_obstacle_avoidance.png) |
| *`butler_robot` positioned at `table_1` awaiting customer confirmation.* | *`butler_robot` steering smoothly around a spawned red obstacle box on its way toward `table_3`.* |

- Live regression text log: [evidence/regression_test.log](evidence/regression_test.log)

---

## ✅ Testing

Run the full automated suite from `~/ros2_ws` after sourcing ROS 2 Humble and `install/setup.bash`:

```bash
# 1. Full colcon test suite across all 7 packages
colcon test --packages-select butler_interfaces butler_description butler_gazebo butler_navigation butler_core butler_tools butler_bringup --event-handlers console_cohesion+
colcon test-result --all --verbose

# 2. Direct pytest suite across all 10 test modules in src/butler_core/test/
python3 -m pytest -v src/butler_core/test/

# 3. Python style & XML/Xacro/SDF lint checks
ament_flake8 src/
ament_xmllint \
  src/*/package.xml \
  src/butler_description/urdf/*.xacro \
  src/butler_gazebo/models/*/model.sdf \
  src/butler_gazebo/worlds/restaurant.world
```

### Verified Automated Results

| Check | Command Scope | Actual Observed Result |
| :--- | :--- | :--- |
| **`colcon test`** | All `7` workspace packages | Exit code `0` in `38.9 s` (`butler_core`: `54 passed in 32.15 s`; remaining packages have no package-local tests) |
| **`colcon test-result --all --verbose`** | Test result XML summary | `54 tests, 0 errors, 0 failures, 0 skipped` |
| **`python3 -m pytest -v src/butler_core/test/`** | `10` test files (`engine`, batching, efficiency, robustness, fast scenarios, cancel watchdog, readiness gate, state machine, clock resilience, 12 assessment scenario tests) | `54 passed in 31.61s` |
| **`ament_flake8 src/`** | All `32` source & test Python files under `src/` | Exit code `0` (`32 files checked`, `No problems found`) |
| **`ament_xmllint`** | `7` `package.xml`, `3` Xacro, `4` SDF, `1` `.world` (`15` files total) | Exit code `0` (`No problems found`) |

- **Live Gazebo Classic 11 + Nav2 Physical Runs:** Recorded in [docs/ASSESSMENT_FINAL_VERIFICATION.md](docs/ASSESSMENT_FINAL_VERIFICATION.md) and [evidence/regression_test.log](evidence/regression_test.log) (headless Gazebo + Nav2 runs across Scenarios `1`, `2a`, `2b`, `3a`, `3b`, `4a`, `4b`, `5`, `6`, `7` plus startup rejection verification).
- **Interactive Menu Helper:** [run_all_scenarios.sh](run_all_scenarios.sh) provides a numbered bash menu (`1..11`) launching basic `butler_order --tables ...` goals for manual runs alongside separate `butler_confirm` / `butler_cancel` terminals.

---

## 🔧 Troubleshooting

| Symptom | Cause | Fix |
| :--- | :--- | :--- |
| `Package 'butler_*' not found` | ROS 2 or workspace overlay not sourced in the terminal | Run `source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash`. |
| `ORDER REJECTED: Simulation/Nav2 navigation is not ready yet` or `Invalid frame ID "odom"` | Order sent before Gazebo spawn, `/odom`, TF, or Nav2 lifecycle finished starting | Wait for `ros2 run butler_tools butler_status --check` to show `Nav Ready: True` (or pass `--wait-ready 20.0`). |
| `gzserver` hangs on startup or exits with code `255` | Gazebo online model lookup or leftover `gzserver` locking port `11345` | `sim.launch.py` sets `GAZEBO_MODEL_DATABASE_URI=""`. Clean stale processes:<br>`pkill -KILL -x gzserver \|\| true; pkill -KILL -x gzclient \|\| true; pkill -KILL -x rviz2 \|\| true` |
| Gazebo / RViz2 run in WSL2, but windows never appear on Windows | WSLg `weston` compositor stalled (`wayland_responsive=False`) or GPU GL issue | Run `wsl --shutdown` in Windows PowerShell, reopen Ubuntu, launch again, and check `butler_status --check`; try `software_gl:=true`. |
| `butler_robot` does not spawn or `/scan` is missing | Missing `gazebo_ros` / `xacro` dependency or invalid URDF | Install `ros-humble-gazebo-ros-pkgs` & `ros-humble-xacro` and verify with `ament_xmllint src/butler_description/urdf/*.xacro`. |
| Robot gets lost on the map or Nav2 stays `inactive` | Spawn pose changed without updating `amcl.initial_pose`, or `/clock` paused | Keep `sim.launch.py` defaults `x:=-4.5 y:=-3.6 yaw:=0.0` matching `nav2_params.yaml`, and check `ros2 topic hz /clock`. |
| `map_server` fails loading `restaurant_map.yaml` | Missing workspace build or broken path override | Check `src/butler_navigation/maps/` exists and rebuild with `colcon build --symlink-install`. |
| `butler_status` times out after `5s` | `butler_node` is stopped or `ROS_DOMAIN_ID` mismatches between terminals | Run `ros2 node list` to verify `/butler_node` is running in the same `ROS_DOMAIN_ID`. |

---

## ⚠️ Known Limitations

- **WSLg Desktop Window Presentation:** When Microsoft's WSLg `weston` compositor freezes (`wayland_responsive=False`), Gazebo and RViz2 windows stay `IsUnMapped` until the user runs `wsl --shutdown` on Windows. Because `PIL.ImageGrab` and `QScreen.grabWindow` capture blank buffers under WSLg XWayland, all `evidence/` PNGs were captured using Gazebo's simulated camera sensor.
- **Euclidean `"shortest"` Tour Heuristic:** `table_order_policy: 'shortest'` computes straight-line distances between `locations.yaml` poses rather than full Nav2 map-aware path lengths around walls and dynamic obstacles.
- **In-Memory Mid-Trip Queue:** Orders added via `/butler/add_order` are stored in memory inside `butler_node` and do not survive node restarts.
- **Interactive Menu Script Scope:** [run_all_scenarios.sh](run_all_scenarios.sh) sends plain `--tables` goals without setting `--scenario` presets or sending automatic confirmations.

---

## 🔮 Future Improvements

*(Planned enhancements — not yet implemented in this codebase)*

- Query Nav2 `/compute_path_to_pose` distances to score `"shortest"` multi-table routes around partition walls and obstacles.
- Persist queued and completed orders in a local SQLite or JSON ledger across restarts.
- Add multi-robot namespacing (`butler_1`, `butler_2`) and shared-corridor traffic arbitration.
- Simulate tray weight/contact sensors and AprilTag visual alignment at `home_station`.
- Expose `/butler/status` and `/butler/confirm` through a web tablet dashboard via `rosbridge_suite`.

---

## 📚 Documentation

| Document | Purpose |
| :--- | :--- |
| [docs/architecture.md](docs/architecture.md) | Package graph, TF frame tree, state diagram, and action result meanings |
| [docs/design_decisions.md](docs/design_decisions.md) | Generic `tray` invariant, batching cutoff, cancel preemption, and retry rules |
| [docs/ros2_interfaces.md](docs/ros2_interfaces.md) | Exact ROS 2 topics, services, actions, nodes, TF tree, and CLI usage |
| [docs/installation.md](docs/installation.md) | Ubuntu 22.04 + ROS 2 Humble prerequisites and workspace setup |
| [docs/ASSESSMENT_REQUIREMENTS_TRACEABILITY.md](docs/ASSESSMENT_REQUIREMENTS_TRACEABILITY.md) | Traceability matrix linking all 7 scenarios and invariants to source & tests |
| [docs/ASSESSMENT_FINAL_VERIFICATION.md](docs/ASSESSMENT_FINAL_VERIFICATION.md) | Build, pytest (`54` tests), lint, XML, and live Gazebo verification logs |
| [docs/SEVEN_SCENARIO_DEMO_GUIDE.md](docs/SEVEN_SCENARIO_DEMO_GUIDE.md) | Beginner step-by-step live demo commands, timings, and reset steps |
| [docs/GAZEBO_GUI_FIX.md](docs/GAZEBO_GUI_FIX.md) | WSLg Weston freeze root cause, launch hardening, and Windows fix |
| [docs/assessment_checklist.md](docs/assessment_checklist.md) | Command checklist for demonstrating all 7 scenarios |
| [docs/demo_script.md](docs/demo_script.md) | Timed 6–7 minute demo recording script |
| [docs/test_report.md](docs/test_report.md) | Regression test report and Gazebo screenshot capture notes |
| [docs/ros2_interview_questions.md](docs/ros2_interview_questions.md) | 30 project-specific ROS 2, Nav2, Gazebo, and state-machine Q&As |

---

## 👤 Author

- **Author:** Sanjay R (GitHub: [@SANJAYR0107](https://github.com/SANJAYR0107))
- **Repository:** [https://github.com/SANJAYR0107/Goat-Robotics](https://github.com/SANJAYR0107/Goat-Robotics)
- **License:** [Apache License 2.0](https://www.apache.org/licenses/LICENSE-2.0) (as declared in all seven `package.xml` manifests and `setup.py` files)
