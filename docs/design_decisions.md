# Design Decisions & Tray Invariant (`butler_core`)

This document explains why the Butler task-management core was refactored from scenario-specific branching into a single generic invariant implemented in [butler_engine.py](../src/butler_core/butler_core/butler_engine.py), along with the design decisions resolved for ambiguous multi-order and fault-handling cases.

---

## 1. Core Design Principle: One `tray` Invariant

Rather than encoding separate conditional state flows for kitchen timeouts, table timeouts, pre-pickup cancellation, post-pickup cancellation, and partial multi-table combinations, all routing decisions follow one pure-Python invariant:

- **`tray` holds the set of undelivered orders currently carried after kitchen pickup confirmation.**
- **Before kitchen pickup confirmation**, `tray` is empty (`set()`).
- **At kitchen pickup confirmation**, all currently active batched tables are placed onto `tray`.
- **At table delivery confirmation**, that table is removed from `tray` (`tray.discard(table_id)`).
- **At table timeout, rejection, navigation abort, or post-pickup cancellation**, the undelivered table **stays on `tray`**.
- **Single next-destination rule (`_advance_after_stop`):**
  1. If any active pending table remains, navigate to the next pending table (`GOING_TO_TABLE`).
  2. Otherwise, if `tray` is non-empty, return to `kitchen` (`RETURNING_TO_KITCHEN`) to unload undelivered food, then go `home`.
  3. Otherwise (`tray` is empty), return directly `home` (`RETURNING_HOME`).

### Why This Replaced Seven Special Cases

1. **Zero duplicated return logic:** Kitchen timeout clears pending tables before pickup, so `tray` stays empty and rule (3) routes directly `home`. Cancellation before pickup works identically.
2. **Automatic unloading on partial failure:** If Table 1 succeeds (`tray` loses `table_1`), Table 2 is cancelled mid-route (`table_2` stays in `tray`), and Table 3 times out (`table_3` stays in `tray`), after the last active table finishes, `tray` is `{'table_2', 'table_3'}` (non-empty), so rule (2) automatically routes through `kitchen` before `home`.
3. **Pure-Python testability:** `ButlerEngine` contains zero ROS imports (`test_butler_engine_has_zero_ros_imports`) and accepts an injected `clock_fn`, allowing deterministic scenario verification in milliseconds alongside thin ROS adapters ([state_machine.py](../src/butler_core/butler_core/state_machine.py), [butler_node.py](../src/butler_core/butler_core/butler_node.py)).

---

## 2. Scenario-to-Rule Mapping (7 Original Assessment Scenarios)

All **7 original assessment scenarios** (where only Scenario `3` has subcases `3a` and `3b`, and Scenarios `2` and `4` are exercised via internal execution variants `2a+2b` and `4a+4b`) map to the same single `tray` invariant:

| Assessment Scenario | Internal ID(s) | Starting Condition / Trigger | Tray Effect | Exercised Rule / Transition | Final Outcome |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Scenario 1 — Normal Delivery** | `1` | Auto pickup at kitchen; auto delivery at `table_1` | `{'table_1'} -> {}` | No pending tables + empty `tray` -> `RETURNING_HOME` | `COMPLETED` (`success=True`) |
| **Scenario 2 — Confirmation Timeout** | `2a` (kitchen), `2b` (table) | Kitchen wait expires (`2a`, `manual`), or auto pickup then table wait expires (`2b`, `table_only`) | `{}` (`2a`) / `{'table_1'}` (`2b`) | Empty `tray` -> `RETURNING_HOME` (`2a`); non-empty `tray` -> `RETURNING_TO_KITCHEN -> RETURNING_HOME` (`2b`) | `FAILED` (`success=False`) |
| **Scenario 3 — Timeout Subcases (`3a` / `3b`)** | `3a`, `3b` | `3a`: kitchen wait expires (`manual`)<br>`3b`: kitchen confirm accepted, `table_2` wait expires (`manual`) | `{}` (`3a`) / `{'table_2'}` (`3b`) | `3a`: skips tables -> `RETURNING_HOME`<br>`3b`: non-empty `tray` -> `RETURNING_TO_KITCHEN -> RETURNING_HOME` | `FAILED` (`success=False`) |
| **Scenario 4 — Cancellation** | `4a` (to table), `4b` (to kitchen) | `4a`: cancelled while `GOING_TO_TABLE` after pickup<br>`4b`: cancelled while `GOING_TO_KITCHEN` before pickup | `{'table_1'}` (`4a`) / `{}` (`4b`) | Preempt Nav2 (await cancel ack) -> `4a` unloads at kitchen then `home`; `4b` goes directly `home` | `CANCELLED` (`success=False`) |
| **Scenario 5 — Multiple Successful Orders** | `5` | `table_1`, `table_2`, `table_3` ordered; all confirmed/auto | Removed one-by-one until `{}` | Pending queue drains via shortest tour -> empty `tray` -> `RETURNING_HOME` | `COMPLETED` (`success=True`) |
| **Scenario 6 — Table Timeout w/ Remaining** | `6` | `table_1` wait expires; `table_2` and `table_3` delivered | `{'table_1','table_2','table_3'} -> {'table_1'}` | Timed-out `table_1` stays in `tray`; continues `table_2`, `table_3`; non-empty `tray` -> `RETURNING_TO_KITCHEN -> RETURNING_HOME` | `COMPLETED` (`success=True`, `delivered=['table_2','table_3']`, `timed_out=['table_1']`) |
| **Scenario 7 — Specific Table Cancellation** | `7` | `table_2` cancelled mid-route; `table_1` and `table_3` delivered | `{'table_1','table_2','table_3'} -> {'table_2'}` | Skips cancelled `table_2`; delivers `table_1`, `table_3`; non-empty `tray` -> `RETURNING_TO_KITCHEN -> RETURNING_HOME` | `COMPLETED` (`success=True`, `delivered=['table_1','table_3']`, `cancelled=['table_2']`) |

---

## 3. Resolved Ambiguity & Engineering Decisions

### D1. Cancellation Semantics & Distinction vs. Timeout
- Cancelling a table via `/butler/cancel` while **waiting for confirmation at that table** (`WAITING_TABLE_CONFIRM`) is recorded in `cancelled_tables` (not `timed_out_tables`), keeps the food on `tray`, cancels the active confirmation timer, and immediately routes to the next pending table or kitchen/home.
- Cancelling a table that has **already been delivered** is rejected (`accepted=False`, clear reason in `message`).
- Cancelling all remaining pending tables individually before pickup clears `pending`, leaves `tray` empty, preempts kitchen navigation, and routes directly `home`.

### D2. Mid-Trip Orders, Queueing & Batching Cutoff
- A dedicated incremental service `/butler/add_order` (`butler_interfaces/srv/AddOrder`) accepts new orders even while the robot is busy, while `/butler/deliver_order` (`DeliverOrder.action`) remains backward-compatible and rejects concurrent action goals when busy.
- **Kitchen pickup confirmation (`WAITING_KITCHEN_CONFIRM -> accept=True`) is the exact batch cutoff:**
  - Orders arriving in `IDLE` start a trip immediately.
  - Orders arriving during `GOING_TO_KITCHEN` or `WAITING_KITCHEN_CONFIRM` join the current kitchen pickup batch.
  - Orders arriving after pickup enter `queued_orders` and automatically launch as the next batched trip once the robot returns `IDLE` at home.
- Invalid table IDs, duplicate explicit `order_id`s, and tables that already have an active undelivered order (pending, active, or queued) are rejected with an explanatory message to prevent double delivery.

### D3. Table Visit Ordering Policy (`table_order_policy`)
- Controlled by ROS parameter `table_order_policy` in [butler_params.yaml](../src/butler_core/config/butler_params.yaml):
  - `"shortest"` (default): Evaluates exact brute-force permutations (`itertools.permutations` up to 7 pending tables; greedy nearest-neighbor above 7) using planar Euclidean distances from [locations.yaml](../src/butler_navigation/config/locations.yaml) starting from `'kitchen'`.
  - `"received"`: Visits tables strictly in FIFO arrival order.

### D4. Nav2 Cancel Preemption & Event Serialization
- On cancellation during `GOING_TO_*`, `NavigationClient` calls `cancel_goal_async()` immediately and holds the replacement Nav2 goal (`home` or `kitchen`) until `get_result_async()` completes for the canceled goal (~50–100 ms), preventing `bt_navigator` from aborting replacement goals (`status=6`).
- All external triggers (`start_order`, `add_order`, `confirm`, `cancel`, `timeout`, `nav_result`) enter a single FIFO `queue.SimpleQueue` processed by a dedicated worker thread in `ButlerStateMachine` with monotonic `wait_seq` timer tokens. Confirmation vs. timeout races always have strictly one winner and leave waits immediately with zero polling loops.

### D5. Nav2 Failure Retry & Fallback (`max_nav_retries`)
- Controlled by `max_nav_retries` (default `1` in `butler_params.yaml`).
- On the first Nav2 abort/rejection for any navigation leg, `ButlerEngine` retries the same target once with a fresh `nav_seq`.
- If the retry also fails, `ButlerEngine` marks `_nav_failed = True` and applies the tray fallback invariant:
  - `GOING_TO_KITCHEN` -> empty tray -> `RETURNING_HOME -> FAILED`.
  - `GOING_TO_TABLE` -> order remains on `tray` (`timed_out_tables` updated) -> visits remaining pending tables or returns via `kitchen` -> `home` -> `FAILED`.
  - `RETURNING_TO_KITCHEN` -> fallback directly to `RETURNING_HOME -> FAILED` so the robot never hangs indefinitely.

### D6. Per-Location YAML Timeouts & Fast Mock Server
- Separate ROS YAML parameters `kitchen_timeout_sec` and `table_timeout_sec` (default `15.0` s) allow short timeouts in tests while keeping `DeliverOrder.Goal.confirm_timeout_sec > 0` as a per-goal override and `confirm_timeout_sec` as a fallback.
- Setting `use_mock_nav:=true` launches `mock_nav_server` (mock `/navigate_to_pose` with configurable `arrival_delay_sec` and dynamic `fail_count`) instead of Gazebo and Nav2, enabling all seven ROS-level scenarios and edge-case tests to run in under 10 seconds.
