# Phase 5 Final Validation & Test Report

**Workspace:** `~/ros2_ws`  
**Environment:** Ubuntu 22.04.5 LTS, ROS 2 Humble, Gazebo Classic 11 (`11.10.2`), Nav2 (`1.1.20`), Python `3.10.12`  
**Regression Log:** [evidence/regression_test.log](../evidence/regression_test.log)

---

## 1. Full Workspace Build (`colcon build --symlink-install`)

All 7 workspace packages built cleanly with exit code `0` (`12.6 s`), zero errors, and zero warnings:
- `butler_description` (`0.33 s`)
- `butler_gazebo` (`0.35 s`)
- `butler_interfaces` (`1.61 s`)
- `butler_navigation`
- `butler_tools`
- `butler_core` (`5.13 s`)
- `butler_bringup` (`1.86 s`)

---

## 2. Unit Tests (`pytest`)

Command: `python3 -m pytest -v ~/ros2_ws/src/butler_core/test/test_state_machine.py`
- **Result:** `7 passed in 0.09 s` (historical Phase 5 `test_state_machine.py` snapshot covering unit paths mapped across the 7 assessment behaviors).

---

## 3. Direct CLI Order Test (Task 2)

Launched `ros2 launch butler_bringup restaurant_butler.launch.py gazebo_gui:=false use_rviz:=false` and executed:
1. `ros2 run butler_tools butler_order --tables table_1`
2. `ros2 run butler_tools butler_confirm --location kitchen` (`accepted=True | Confirmed at "kitchen".`)
3. `ros2 run butler_tools butler_confirm --location table_1` (`accepted=True | Confirmed at "table_1".`)
4. `ros2 run butler_tools butler_status` (`state=IDLE(0) ... | Ready for orders at home.`)

**Result (`ORDER_CLI_EXIT_CODE=0`):**
- Order accepted for `['table_1']`
- Feedback progressed: `GOING_TO_KITCHEN` -> `WAITING_KITCHEN_CONFIRM` -> `GOING_TO_TABLE` -> `WAITING_TABLE_CONFIRM` -> `RETURNING_HOME` -> `COMPLETED` -> `IDLE`
- Final CLI Result: `[RESULT] status=4 success=True final_state=7 delivered=['table_1'] cancelled=[] timed_out=[]`

---

## 4. Historical Phase 5 Live Integration Regression (`evidence/regression_test.log`)

Executed against live Gazebo Classic 11 + Nav2 (`confirm_timeout_sec:=5.0`), duration `9m40s`, exit code `0`.

*(Note: Row `#` below reflects the chronological run index in `evidence/regression_test.log`; the **Assessment Mapping** column shows the corresponding ID among the **7 original assessment scenarios**.)*

| Run `#` | Phase 5 Test Case | Original Assessment Mapping | Nav Destinations Visited | Delivered | Cancelled | Timed Out | Final Pose (`map`) & Home Error | Result (`final_state`, `success`) |
| :- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | Single-table delivery (`table_1`) | Scenario 1 *(manual confirm)* | `kitchen -> table_1 -> home` | `['table_1']` | `[]` | `[]` | `(-4.392, -3.490)`, `0.155 m` | `COMPLETED (7)`, `True` |
| 2 | Kitchen confirmation timeout | Scenario 2 (`2a`) / 3a | `kitchen -> home` | `[]` | `[]` | `[]` | `(-4.420, -3.499)`, `0.129 m` | `FAILED (9)`, `False` |
| 3 | Table timeout after pickup (`table_2`) | Scenario 3b | `kitchen -> table_2 -> kitchen -> home` | `[]` | `[]` | `['table_2']` | `(-4.393, -3.467)`, `0.171 m` | `FAILED (9)`, `False` |
| 4 | Cancel before kitchen pickup | Scenario 4 (`4b`) | `kitchen -> home` | `[]` | `['table_1']` | `[]` | `(-4.519, -3.455)`, `0.146 m` | `CANCELLED (8)`, `False` |
| 5 | Cancel after kitchen pickup | Scenario 4 (`4a`) | `kitchen -> table_1 -> kitchen -> home` | `[]` | `['table_1']` | `[]` | `(-4.408, -3.477)`, `0.154 m` | `CANCELLED (8)`, `False` |
| 6 | Multi-table all confirmed | Scenario 5 *(manual confirm)* | `kitchen -> table_1 -> table_2 -> table_3 -> home` | `['table_1', 'table_2', 'table_3']` | `[]` | `[]` | `(-4.379, -3.525)`, `0.142 m` | `COMPLETED (7)`, `True` |
| 7 | Multi-table partial cancel (`table_2`) & timeout (`table_3`) | Scenarios 6 & 7 combined | `kitchen -> table_1 -> table_3 -> kitchen -> home` | `['table_1']` | `['table_2']` | `['table_3']` | `(-4.429, -3.459)`, `0.158 m` | `COMPLETED (7)`, `True` |

**Dynamic Obstacle Avoidance Verification:**
- Spawned `dynamic_test_box` (`0.60 × 0.60 × 0.80 m`) at `(-2.6, -3.2)` on the `home -> table_3` corridor.
- Nav2 detected the obstacle via `/scan` and navigated around it to `table_3`: `status=4 (SUCCEEDED)`, `final_pose=(-0.706, -2.738, -0.197)`.

---

## 5. Evidence Files (`~/ros2_ws/evidence/`)

- [01_gazebo_restaurant_overview.png](../evidence/01_gazebo_restaurant_overview.png) — Gazebo Classic 11 restaurant overview with robot at Home station.
- [03_robot_at_kitchen.png](../evidence/03_robot_at_kitchen.png) — Butler robot arrived at Kitchen pickup counter.
- [04_robot_at_table_1.png](../evidence/04_robot_at_table_1.png) — Butler robot arrived at Dining Table 1.
- [05_dynamic_obstacle_avoidance.png](../evidence/05_dynamic_obstacle_avoidance.png) — Butler robot steering around spawned dynamic obstacle box.
- [regression_test.log](../evidence/regression_test.log) — Complete live output of Scenarios 1–7 and dynamic obstacle test.

**RViz2 Screenshot Limitation:** Desktop/X11 screenshot capture (`PIL.ImageGrab` and `PyQt5.QScreen.grabWindow`) returned blank RGB buffers (`0,0,0,255`) for XWayland-composited windows under WSLg (`DISPLAY=:0`, `WAYLAND_DISPLAY=wayland-0`), and no Wayland capture utility (`grim`/`scrot`/`import`) is installed without modifying system packages. Therefore, RViz2 could not be screenshotted programmatically, while Gazebo scenes were captured directly via Gazebo's `libgazebo_ros_camera.so` renderer.
