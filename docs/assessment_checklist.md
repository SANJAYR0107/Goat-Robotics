# Assessment Demonstration Checklist (All 7 Scenarios)

**Pre-Launch Setup (Terminal 1):**
```bash
cd /home/sanjay/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch butler_bringup restaurant_butler.launch.py confirm_timeout_sec:=8.0
```
*(Wait until Gazebo spawns `butler_robot` at Home `(-4.50, -3.60)` and RViz2 shows the converged green AMCL cloud.)*

**Status Monitor (Terminal 3):**
```bash
ros2 run butler_tools butler_status --watch
```
Verify initial status: `state=IDLE(0)`, `carrying_food=False`, `current_target=""`.

---

## Scenario 1 — Single-Table Delivery (Happy Path)
- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --tables table_1
  # When state == WAITING_KITCHEN_CONFIRM:
  ros2 run butler_tools butler_confirm --location kitchen
  # When state == WAITING_TABLE_CONFIRM (table_1):
  ros2 run butler_tools butler_confirm --location table_1
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> GOING_TO_TABLE -> WAITING_TABLE_CONFIRM -> RETURNING_HOME -> COMPLETED -> IDLE`
- **Confirmation Events:** Kitchen accepted (`carrying_food: False -> True`), `table_1` accepted (`carrying_food: True -> False`).
- **Expected Lists:** `delivered=['table_1']`, `cancelled=[]`, `timed_out=[]`
- **Final Position & Result:** Robot parked at `home` `(-4.50, -3.60, yaw=0.0)` (within tolerance `0.18 m`); `success=True`, `final_state=7 (COMPLETED)`.

---

## Scenario 2 — Kitchen Confirmation Timeout
- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --tables table_1
  # Do NOT send kitchen confirmation; wait 8.0s for timer expiration.
  ```
- **Expected Navigation Route:** `home -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> RETURNING_HOME -> FAILED -> IDLE`
- **Confirmation Events:** None (`remaining_wait_sec` expires to `0.0s`; `carrying_food` remains `False`).
- **Expected Lists:** `delivered=[]`, `cancelled=[]`, `timed_out=[]`
- **Final Position & Result:** Robot returns directly to `home` `(-4.50, -3.60)`; `success=False`, `final_state=9 (FAILED)`.

---

## Scenario 3 — Table Confirmation Timeout After Food Pickup
- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --tables table_2
  # When state == WAITING_KITCHEN_CONFIRM:
  ros2 run butler_tools butler_confirm --location kitchen
  # When state == WAITING_TABLE_CONFIRM (table_2): do NOT confirm; wait 8.0s.
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_2 -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> GOING_TO_TABLE -> WAITING_TABLE_CONFIRM -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> FAILED -> IDLE`
- **Confirmation Events:** Kitchen accepted (`carrying_food=True`), `table_2` timed out (food returned to `kitchen`, then unloaded -> `carrying_food=False`).
- **Expected Lists:** `delivered=[]`, `cancelled=[]`, `timed_out=['table_2']`
- **Final Position & Result:** Robot unloads at `kitchen`, returns to `home` `(-4.50, -3.60)`; `success=False`, `final_state=9 (FAILED)`.

---

## Scenario 4 — Cancellation Before Food Pickup
- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --tables table_1
  # After 3-5 seconds while state == GOING_TO_KITCHEN:
  ros2 run butler_tools butler_cancel --all
  ```
- **Expected Navigation Route:** `home -> (mid-route to kitchen) -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> RETURNING_HOME -> CANCELLED -> IDLE`
- **Confirmation Events:** None; active Nav2 goal preempted and `home` goal dispatched after cancel completes.
- **Expected Lists:** `delivered=[]`, `cancelled=['table_1']`, `timed_out=[]`
- **Final Position & Result:** Robot returns directly to `home` `(-4.50, -3.60)`; `success=False`, `final_state=8 (CANCELLED)`.

---

## Scenario 5 — Cancellation After Food Pickup
- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --tables table_1
  # When state == WAITING_KITCHEN_CONFIRM:
  ros2 run butler_tools butler_confirm --location kitchen
  # After 3-5 seconds while state == GOING_TO_TABLE (table_1):
  ros2 run butler_tools butler_cancel --all
  ```
- **Expected Navigation Route:** `home -> kitchen -> (mid-route to table_1) -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> GOING_TO_TABLE -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> CANCELLED -> IDLE`
- **Confirmation Events:** Kitchen accepted (`carrying_food=True`), full order cancelled mid-route -> Nav2 preempted -> returned to `kitchen` to unload -> returned `home`.
- **Expected Lists:** `delivered=[]`, `cancelled=['table_1']`, `timed_out=[]`
- **Final Position & Result:** Robot unloads at `kitchen`, returns to `home` `(-4.50, -3.60)`; `success=False`, `final_state=8 (CANCELLED)`.

---

## Scenario 6 — Multi-Table Delivery (All Confirmed)
- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --tables table_1 table_2 table_3
  # Confirm each stop as state enters WAITING_*_CONFIRM:
  ros2 run butler_tools butler_confirm --location kitchen
  ros2 run butler_tools butler_confirm --location table_1
  ros2 run butler_tools butler_confirm --location table_2
  ros2 run butler_tools butler_confirm --location table_3
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> table_2 -> table_3 -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> GOING_TO_TABLE (table_1) -> WAITING_TABLE_CONFIRM -> GOING_TO_TABLE (table_2) -> WAITING_TABLE_CONFIRM -> GOING_TO_TABLE (table_3) -> WAITING_TABLE_CONFIRM -> RETURNING_HOME -> COMPLETED -> IDLE`
- **Confirmation Events:** Kitchen + all 3 tables confirmed in sequence.
- **Expected Lists:** `delivered=['table_1', 'table_2', 'table_3']`, `cancelled=[]`, `timed_out=[]`
- **Final Position & Result:** Robot skips unnecessary kitchen return and parks at `home` `(-4.50, -3.60)`; `success=True`, `final_state=7 (COMPLETED)`.

---

## Scenario 7 — Multi-Table Delivery with Partial Cancellation & Timeout
- **Commands (Terminal 2):**
  ```bash
  ros2 run butler_tools butler_order --tables table_1 table_2 table_3
  # When state == WAITING_KITCHEN_CONFIRM:
  ros2 run butler_tools butler_confirm --location kitchen
  # While heading to table_1 (state == GOING_TO_TABLE):
  ros2 run butler_tools butler_cancel --tables table_2
  # When arriving at table_1:
  ros2 run butler_tools butler_confirm --location table_1
  # Robot skips table_2 and navigates to table_3; do NOT confirm at table_3 (wait 8.0s).
  ```
- **Expected Navigation Route:** `home -> kitchen -> table_1 -> table_3 -> kitchen -> home`
- **Expected State Transitions:**
  `IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN_CONFIRM -> GOING_TO_TABLE (table_1) -> WAITING_TABLE_CONFIRM -> GOING_TO_TABLE (table_3) -> WAITING_TABLE_CONFIRM -> RETURNING_TO_KITCHEN -> RETURNING_HOME -> COMPLETED -> IDLE`
- **Confirmation Events:** Kitchen confirmed; `table_2` cancelled mid-route; `table_1` confirmed; `table_3` timed out -> robot returns to `kitchen` to unload undelivered items before returning `home`.
- **Expected Lists:** `delivered=['table_1']`, `cancelled=['table_2']`, `timed_out=['table_3']`
- **Final Position & Result:** Robot parked at `home` `(-4.50, -3.60)`; `success=True`, `final_state=7 (COMPLETED)`.
