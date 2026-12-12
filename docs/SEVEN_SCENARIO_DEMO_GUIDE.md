# Seven-Scenario Manual Demonstration & Testing Guide

## 1. Startup Procedure

Every new Ubuntu 22.04 terminal needs the ROS 2 Humble and workspace overlays sourced:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### Terminal 1 — Launch Full Simulation, Nav2 & Butler Node

```bash
ros2 launch butler_bringup restaurant_butler.launch.py
```

*(Headless alternative without GUI windows: `ros2 launch butler_bringup restaurant_butler.launch.py gazebo_gui:=false use_rviz:=false`.)*

If you observe `[GUI ERROR] WSLg Weston compositor ... is unresponsive` or Gazebo does not appear on your Windows desktop:
1. Close Linux terminals and run `wsl --shutdown` in **Windows PowerShell**.
2. Reopen Ubuntu 22.04 and relaunch `restaurant_butler.launch.py` (add `software_gl:=true` if Windows vGPU OpenGL glitches).

### Terminal 2 — Wait for Readiness & Verify GUI / Topics

Wait until readiness turns `True` before running scenarios:

```bash
ros2 run butler_tools butler_status --check
```

Confirm:
- `Nav Ready: True` (verifies Gazebo running, `butler_robot` spawned, `/clock`, `/odom`, `map->odom->base_footprint->laser_link` TF, `/navigate_to_pose`, and all 6 Nav2 lifecycle nodes active)
- `GUI Check: DISPLAY=:0 wayland_responsive=True` (when running with GUI on Windows desktop)
- Optional rate check: `ros2 topic hz /odom` and `ros2 topic hz /clock`

Leave Terminal 2 watching live robot status throughout the demo:

```bash
ros2 run butler_tools butler_status --watch
```

Use **Terminal 3** for `butler_order` commands and **Terminal 4** for `butler_confirm` / `butler_cancel` commands while orders run.

---

## 2. Executing All Seven Assessment Scenarios

The original assessment contains **7 scenarios** (with subcases **only** under Scenario `3`: `3a` and `3b`). Internally, `butler_order --scenario <id>` uses **10 internal execution IDs** (`2=2a+2b`, `3=3a/3b`, `4=4a+4b`):

| Original assessment | Internal test execution |
| :--- | :--- |
| 1 | 1 |
| 2 | 2a + 2b |
| 3a | 3a |
| 3b | 3b |
| 4 | 4a + 4b |
| 5 | 5 |
| 6 | 6 |
| 7 | 7 |

Each scenario finishes with the robot back at `home` and state `IDLE`. Pass a comfortable `--timeout` (e.g., `20.0` seconds) for manual steps so you have ample time to run commands in Terminal 4.

### Scenario 1 — Automatic Delivery
- **Terminal 3:**
  ```bash
  ros2 run butler_tools butler_order --scenario 1
  ```
- **Terminal 4:** No command required (`confirm_mode='auto'`).
- **Gazebo observation:** Robot drives `home -> kitchen` (pauses briefly for automatic pickup) `-> table_1` (auto delivery) `-> home`.
- **Expected transitions:** `IDLE -> GOING_TO_KITCHEN -> GOING_TO_TABLE -> RETURNING_HOME -> COMPLETED -> IDLE`.
- **Expected result:** `success=True`, `delivered=['table_1']`, `cancelled=[]`, `timed_out=[]`.

### Scenario 2 — Confirmation Timeout (Internal Executions `2a` + `2b`)
*(Note: Internal test `2a` uses `confirm_mode='manual'` to time out unattended at kitchen; internal test `2b` uses `confirm_mode='table_only'` so the robot auto-collects at kitchen and times out unattended at `table_1`, unloading via `kitchen` before returning `home`.)*
- **Internal Execution `2(a)` — Kitchen timeout (Terminal 3):**
  ```bash
  ros2 run butler_tools butler_order --scenario 2a --timeout 8.0
  ```
  Wait in Terminal 4 without confirming. Robot travels `home -> kitchen`, waits `8s`, times out, and returns straight `home`.
  - **Transitions:** `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> RETURNING_HOME -> FAILED -> IDLE`.
  - **Result:** `success=False`, `final_state=9`, `delivered=[]`.

- **Internal Execution `2(b)` — Table timeout after auto pickup (Terminal 3):**
  ```bash
  ros2 run butler_tools butler_order --scenario 2b --timeout 8.0
  ```
  Wait in Terminal 4 without confirming at `table_1`. Robot travels `home -> kitchen -> table_1`, waits `8s`, times out carrying food, returns to `kitchen` to unload, then returns `home`.
  - **Transitions:** `IDLE -> GOING_TO_KITCHEN -> GOING_TO_TABLE -> WAITING_TABLE_CONFIRM -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> FAILED -> IDLE`.
  - **Result:** `success=False`, `final_state=9`, `timed_out=['table_1']`.

### Scenario 3 — Timeout Subcases (`3a` and `3b`)
- **Subcase `3(a)` — Kitchen timeout after reaching kitchen (`confirm_mode='manual'`) (Terminal 3):**
  ```bash
  ros2 run butler_tools butler_order --scenario 3a --timeout 8.0
  ```
  Do not confirm at kitchen. Robot visits `kitchen`, times out, skips table, and returns direct `home` (`final_state=9`, `timed_out=[]`).

- **Subcase `3(b)` — Table timeout after receiving food (`confirm_mode='manual'`) (Terminal 3):**
  ```bash
  ros2 run butler_tools butler_order --scenario 3b --timeout 20.0
  ```
  - **Timing & Terminal 4:** As soon as Terminal 2 prints `WAITING_KITCHEN_CONFIRM`, run:
    ```bash
    ros2 run butler_tools butler_confirm --location kitchen
    ```
  - Let the robot reach `table_2` (`WAITING_TABLE_CONFIRM`) and wait `20s` without confirming.
  - **Gazebo observation:** Robot leaves `kitchen -> table_2`, waits, retains undelivered `table_2` food on tray (`carrying_food=True`), returns to `kitchen` to unload, then `home`.
  - **Result:** `success=False`, `final_state=9`, `timed_out=['table_2']`.

### Scenario 4 — Navigation Cancellation (Internal Executions `4a` + `4b`)
- **Internal Execution `4(a)` — Cancel while going to table (Terminal 3):**
  ```bash
  ros2 run butler_tools butler_order --scenario 4a
  ```
  - **Timing & Terminal 4:** Wait until the robot passes `kitchen` and Terminal 2 shows `GOING_TO_TABLE` while moving toward `table_1`, then run:
    ```bash
    ros2 run butler_tools butler_cancel --all
    ```
  - **Gazebo observation:** Robot stops mid-path once Nav2 acknowledges cancel, turns back to `kitchen` to unload food, then returns `home`.
  - **Transitions:** `IDLE -> GOING_TO_KITCHEN -> GOING_TO_TABLE -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> CANCELLED -> IDLE`.
  - **Result:** `success=False`, `final_state=8`, `cancelled=['table_1']`.

- **Internal Execution `4(b)` — Cancel while going to kitchen (Terminal 3):**
  ```bash
  ros2 run butler_tools butler_order --scenario 4b
  ```
  - **Timing & Terminal 4:** While Terminal 2 shows `GOING_TO_KITCHEN` on the way from `home`, run:
    ```bash
    ros2 run butler_tools butler_cancel --all
    ```
  - **Gazebo observation:** Robot aborts kitchen navigation after cancel ack and returns directly `home` (never reaches kitchen pickup).
  - **Transitions:** `IDLE -> GOING_TO_KITCHEN -> RETURNING_HOME -> CANCELLED -> IDLE`.
  - **Result:** `success=False`, `final_state=8`, `cancelled=['table_1']`.

### Scenario 5 — Multiple Successful Orders
- **Terminal 3 (automatic confirmation across all 3 tables):**
  ```bash
  ros2 run butler_tools butler_order --scenario 5
  ```
  *(Or manual confirmations with `--tables table_1 table_2 table_3 --confirm-mode manual --timeout 20.0`, running `butler_confirm` at kitchen and each table.)*
- **Gazebo observation:** Robot visits `kitchen -> table_1 -> table_2 -> table_3 -> home` without revisiting `kitchen` (`tray` becomes empty after `table_3`).
- **Expected result:** `success=True`, `final_state=7`, `delivered=['table_1', 'table_2', 'table_3']`.

### Scenario 6 — Timeout at One Table in a Multi-Table Order
- **Terminal 3:**
  ```bash
  ros2 run butler_tools butler_order --scenario 6 --timeout 15.0
  ```
- **Timing & Terminal 4:**
  1. Wait while robot arrives at `table_1` (`WAITING_TABLE_CONFIRM`) and let `table_1` time out after `15s`.
  2. When robot reaches `table_2` (`WAITING_TABLE_CONFIRM`), run:
     ```bash
     ros2 run butler_tools butler_confirm --location table_2
     ```
  3. When robot reaches `table_3` (`WAITING_TABLE_CONFIRM`), run:
     ```bash
     ros2 run butler_tools butler_confirm --location table_3
     ```
- **Gazebo observation:** `kitchen -> table_1 -> table_2 -> table_3 -> kitchen (unload table_1) -> home`.
- **Expected result:** `success=True`, `final_state=7`, `delivered=['table_2', 'table_3']`, `timed_out=['table_1']`.

### Scenario 7 — Specific Table Cancellation in a Multi-Table Order
- **Terminal 3:**
  ```bash
  ros2 run butler_tools butler_order --scenario 7 --timeout 20.0
  ```
- **Timing & Terminal 4:**
  1. Immediately after pickup (`GOING_TO_TABLE` toward `table_1`), cancel `table_2` only:
     ```bash
     ros2 run butler_tools butler_cancel --tables table_2
     ```
  2. Confirm `table_1` when robot arrives (`WAITING_TABLE_CONFIRM`):
     ```bash
     ros2 run butler_tools butler_confirm --location table_1
     ```
  3. Robot drives straight past/without `table_2` to `table_3`; confirm `table_3`:
     ```bash
     ros2 run butler_tools butler_confirm --location table_3
     ```
- **Gazebo observation:** `kitchen -> table_1 -> table_3` (`table_2` skipped) `-> kitchen (unload cancelled table_2 order) -> home`.
- **Expected result:** `success=True`, `final_state=7`, `delivered=['table_1', 'table_3']`, `cancelled=['table_2']`.

---

## 3. Reset & Clean Shutdown Procedure

- **Between scenarios:** **No Gazebo restart is required.** Every scenario returns the robot to `home` and resets state to `IDLE`. Confirm `state=IDLE(0)` and `Nav Ready: True` in `butler_status --watch` / `butler_status --check`, then submit the next command.
- **If a CLI wait needs aborting or state looks stuck:** Press `Ctrl+C` in Terminal 3, cancel any active order (`ros2 run butler_tools butler_cancel --all`), wait until state returns to `IDLE`, and retry.
- **Full shutdown / clean restart (avoiding duplicate nodes or Gazebo port `11345` errors):**
  1. Press `Ctrl+C` in Terminal 1 (`restaurant_butler.launch.py`) and wait ~3 seconds.
  2. Verify no leftover simulation or Nav2 processes remain (use one pattern per `pkill` invocation):
     ```bash
     pkill -KILL -x gzserver || true
     pkill -KILL -x gzclient || true
     pkill -KILL -x rviz2 || true
     pkill -KILL -f butler_node || true
     pkill -KILL -f controller_server || true
     pkill -KILL -f planner_server || true
     pkill -KILL -f bt_navigator || true
     ```

---

## 4. Demo Video Recording Checklist

- [ ] **Intro & Startup:** Show `ros2 launch butler_bringup restaurant_butler.launch.py`, Gazebo + RViz2 visible, `butler_status --check` showing `Nav Ready: True`.
- [ ] **Scenario 1:** Show `butler_order --scenario 1` completing `home -> kitchen -> table_1 -> home` with zero prompts.
- [ ] **Scenario 2 (internal `2a`/`2b`) & Scenario 3 (`3a`/`3b`):** Show kitchen timeout direct return vs. table timeout returning via kitchen.
- [ ] **Scenario 4 (internal `4a`/`4b`):** Show live Nav2 path preemption via `butler_cancel --all` both after and before kitchen pickup.
- [ ] **Scenario 5:** Show full 3-table route returning straight home after `table_3`.
- [ ] **Scenario 6:** Show `table_1` timeout + `table_2`/`table_3` confirm + kitchen unload before home.
- [ ] **Scenario 7:** Show `butler_cancel --tables table_2` causing `table_2` to be skipped and unloaded at kitchen after `table_3`.
