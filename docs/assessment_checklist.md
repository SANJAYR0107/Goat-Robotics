# Assessment Demonstration Checklist (7 Original Assessment Scenarios)

**Scope:** This checklist covers the **7 original assessment scenarios** (where only Scenario `3` has subcases `3a` and `3b`). Internally, `butler_order --scenario <id>` and [run_all_scenarios.sh](../run_all_scenarios.sh) expose **10 internal test executions** (`1, 2a, 2b, 3a, 3b, 4a, 4b, 5, 6, 7`) using the mapping below:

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

**Pre-Launch Setup (Terminal 1):**
```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch butler_bringup restaurant_butler.launch.py confirm_timeout_sec:=8.0
```
*(Wait until Gazebo spawns `butler_robot` at Home `(-4.50, -3.60)` and RViz2 shows the converged green AMCL cloud.)*

**Status Monitor (Terminal 3):**
```bash
ros2 run butler_tools butler_status --check
ros2 run butler_tools butler_status --watch
```
Verify `Nav Ready: True` and initial status: `state=IDLE(0)`, `carrying_food=False`, `current_target=""`.

---

## Scenario 1 — Normal Delivery (`--scenario 1`)
*Requirement: Home -> Kitchen -> Table -> Home, automatic collection and delivery with no confirmation required.*

- **Command (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 1
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> GOING_TO_TABLE -> RETURNING_HOME -> COMPLETED -> IDLE`
- **Confirmation Events:** None required (`confirm_mode='auto'`).
- **Expected Lists:** `delivered=['table_1']`, `cancelled=[]`, `timed_out=[]`
- **Final Position & Result:** Robot parked at `home` `(-4.50, -3.60, yaw=0.0)` (within tolerance `0.18 m`); `success=True`, `final_state=7 (COMPLETED)`.

---

## Scenario 2 — Confirmation Timeout (`--scenario 2a` and `--scenario 2b`)
*Requirement: Robot starts its task; if nobody attends, it waits for confirmation in the kitchen or at the customer table and returns home after timeout.*

> **Coverage Note:** Internal execution `2a` (`confirm_mode='manual'`) tests unattended timeout at the kitchen, while `2b` (`confirm_mode='table_only'`) uses auto kitchen pickup so an unattended robot reaches `table_1` and times out there (returning via `kitchen` to unload loaded food before `home`). Neither single run alone covers all branches of unattended waiting without switching `confirm_mode`.

### Internal Test `2a` — Kitchen Confirmation Timeout
- **Command (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 2a --timeout 8.0
  # Do NOT send kitchen confirmation; wait 8.0s for timer expiration.
  ```
- **Expected Navigation Route:** `home -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> RETURNING_HOME -> FAILED -> IDLE`
- **Confirmation Events:** None (`carrying_food` stays `False`).
- **Expected Lists:** `delivered=[]`, `cancelled=[]`, `timed_out=[]`
- **Final Position & Result:** Robot returns directly to `home` `(-4.50, -3.60)`; `success=False`, `final_state=9 (FAILED)`.

### Internal Test `2b` — Table Confirmation Timeout (Auto Pickup)
- **Command (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 2b --timeout 8.0
  # Kitchen pickup is automatic (confirm_mode='table_only'); wait 8.0s at table_1 without confirming.
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> GOING_TO_TABLE -> WAITING_TABLE_CONFIRM -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> FAILED -> IDLE`
- **Expected Lists:** `delivered=[]`, `cancelled=[]`, `timed_out=['table_1']`
- **Final Position & Result:** Unloads at `kitchen`, returns to `home`; `success=False`, `final_state=9 (FAILED)`.

---

## Scenario 3 — Timeout Subcases (`3a` and `3b`)

### Subcase `3a` — Kitchen Timeout After Reaching Kitchen (`--scenario 3a`)
*Requirement: Robot reaches kitchen, receives no confirmation -> returns directly home without visiting table or loading food.*

- **Command (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 3a --timeout 8.0
  # Do NOT send kitchen confirmation; wait 8.0s.
  ```
- **Expected Navigation Route:** `home -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> RETURNING_HOME -> FAILED -> IDLE`
- **Expected Lists:** `delivered=[]`, `cancelled=[]`, `timed_out=[]`
- **Final Position & Result:** Robot returns directly to `home`; `success=False`, `final_state=9 (FAILED)`.

### Subcase `3b` — Table Timeout After Receiving Food (`--scenario 3b`)
*Requirement: Robot receives kitchen confirmation, reaches table, nobody confirms -> returns to kitchen first, then home.*

- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 3b --timeout 15.0
  # When state == WAITING_KITCHEN_CONFIRM:
  ros2 run butler_tools butler_confirm --location kitchen
  # When state == WAITING_TABLE_CONFIRM (table_2): do NOT confirm; wait 15.0s.
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_2 -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> GOING_TO_TABLE -> WAITING_TABLE_CONFIRM -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> FAILED -> IDLE`
- **Confirmation Events:** Kitchen accepted (`carrying_food=True`), `table_2` timed out -> unloaded at `kitchen` (`carrying_food=False`).
- **Expected Lists:** `delivered=[]`, `cancelled=[]`, `timed_out=['table_2']`
- **Final Position & Result:** Robot unloads at `kitchen`, returns to `home` `(-4.50, -3.60)`; `success=False`, `final_state=9 (FAILED)`.

---

## Scenario 4 — Navigation Cancellation (`--scenario 4a` and `--scenario 4b`)

### Internal Test `4a` — Cancellation While Going to Table
*Requirement: Cancelled while heading to table -> cancel Nav2 goal cleanly, return to kitchen, then home.*

- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 4a
  # After pickup, while state == GOING_TO_TABLE (table_1):
  ros2 run butler_tools butler_cancel --all
  ```
- **Expected Navigation Route:** `home -> kitchen -> (mid-route to table_1) -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> GOING_TO_TABLE -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> CANCELLED -> IDLE`
- **Expected Lists:** `delivered=[]`, `cancelled=['table_1']`, `timed_out=[]`
- **Final Position & Result:** Unloads at `kitchen`, returns `home`; `success=False`, `final_state=8 (CANCELLED)`.

### Internal Test `4b` — Cancellation While Going to Kitchen
*Requirement: Cancelled while heading to kitchen -> cancel Nav2 goal cleanly, return directly home.*

- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 4b
  # After 3-5 seconds while state == GOING_TO_KITCHEN:
  ros2 run butler_tools butler_cancel --all
  ```
- **Expected Navigation Route:** `home -> (mid-route to kitchen) -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> RETURNING_HOME -> CANCELLED -> IDLE`
- **Expected Lists:** `delivered=[]`, `cancelled=['table_1']`, `timed_out=[]`
- **Final Position & Result:** Returns directly `home`; `success=False`, `final_state=8 (CANCELLED)`.

---

## Scenario 5 — Multiple Successful Orders (`--scenario 5`)
*Requirement: Collect all orders at kitchen, deliver to all requested tables, return home without revisiting kitchen.*

- **Command (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 5
  ```
  *(Or with manual confirmations: `ros2 run butler_tools butler_order --tables table_1 table_2 table_3 --confirm-mode manual --timeout 20.0`, confirming `kitchen`, `table_1`, `table_2`, and `table_3` in order.)*
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> table_2 -> table_3 -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> GOING_TO_TABLE (table_1 -> table_2 -> table_3) -> RETURNING_HOME -> COMPLETED -> IDLE`
- **Expected Lists:** `delivered=['table_1', 'table_2', 'table_3']`, `cancelled=[]`, `timed_out=[]`
- **Final Position & Result:** Robot skips unnecessary kitchen return and parks at `home` `(-4.50, -3.60)`; `success=True`, `final_state=7 (COMPLETED)`.

---

## Scenario 6 — Table Timeout with Remaining Deliveries (`--scenario 6`)
*Requirement: Table 1 times out, robot proceeds to Table 2 and Table 3, then returns to kitchen after the final table before going home.*

- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 6 --timeout 15.0
  # Wait at table_1 until it times out; then confirm table_2 and table_3:
  ros2 run butler_tools butler_confirm --location table_2
  ros2 run butler_tools butler_confirm --location table_3
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> table_2 -> table_3 -> kitchen -> home`
- **Expected Lists:** `delivered=['table_2', 'table_3']`, `cancelled=[]`, `timed_out=['table_1']`
- **Final Position & Result:** Unloads `table_1` at `kitchen`, returns to `home`; `success=True`, `final_state=7 (COMPLETED)`.

---

## Scenario 7 — Specific Table Cancellation (`--scenario 7`)
*Requirement: Cancel `table_2`, skip navigating to `table_2`, deliver `table_1` and `table_3`, then return to kitchen before going home.*

- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --scenario 7 --timeout 20.0
  # While heading to table_1 (state == GOING_TO_TABLE):
  ros2 run butler_tools butler_cancel --tables table_2
  # Confirm table_1 and table_3 on arrival:
  ros2 run butler_tools butler_confirm --location table_1
  ros2 run butler_tools butler_confirm --location table_3
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> table_3 -> kitchen -> home` (`table_2` skipped)
- **Expected Lists:** `delivered=['table_1', 'table_3']`, `cancelled=['table_2']`, `timed_out=[]`
- **Final Position & Result:** Unloads `table_2` at `kitchen`, parks at `home` `(-4.50, -3.60)`; `success=True`, `final_state=7 (COMPLETED)`.
