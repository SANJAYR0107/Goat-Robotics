# Assessment Requirements Traceability Matrix

## 1. Original Assessment Mapping (7 Scenarios) vs. Internal Test Executions (10 Variants)

The original assessment contains **exactly 7 scenarios**, and only Scenario `3` has subcases (`3a` and `3b`). Internal CLI and test suites expose **10 internal execution IDs** (`1, 2a, 2b, 3a, 3b, 4a, 4b, 5, 6, 7`) so each conditional branch of Scenarios `2` and `4` can also be executed automatically and deterministically.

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

---

## 2. Requirements Traceability (7 Original Assessment Scenarios)

All scenarios execute through one generic `tray` invariant (`tray = set of undelivered order IDs picked up at kitchen`) in [butler_engine.py](../src/butler_core/butler_core/butler_engine.py) without hardcoded per-scenario route hacks. Confirmation policy selection (`confirm_mode`) and table ordering (`table_order_policy`) parameterize behavior cleanly per trip.

| Original Assessment Scenario | Internal Execution(s) & Expected Behavior | Implementation Modules & Parameters | Automated Test Evidence | Live Gazebo + Nav2 Evidence *(pre-deadlock-fix full baseline; `1, 2a, 2b` re-verified post-fix)* |
| :--- | :--- | :--- | :--- | :--- |
| **Scenario 1 — Normal delivery:** Home -> Kitchen -> Table -> Home, no confirmation required | **Internal `1`:** `home -> kitchen -> table_1 -> home`; auto pickup, auto deliver, zero confirmations required | `confirm_mode='auto'`; `ButlerEngine._complete_kitchen_pickup()`, `_complete_table_delivery()`; [butler_params.yaml](../src/butler_core/config/butler_params.yaml); `butler_order --scenario 1` ([order_cli.py](../src/butler_tools/butler_tools/order_cli.py)) | `test_scenario_1_automatic_delivery`, `test_engine_confirm_mode_auto_requires_zero_confirmations` | Passed (`['kitchen', 'table_1', 'home']`, `delivered=['table_1']`, `status=4`, `success=True`, `dist_home=0.175m` post-fix) |
| **Scenario 2 — Confirmation timeout:** Wait for confirmation in kitchen or at customer table; return home on timeout | **Internal `2a` (kitchen wait):** `home -> kitchen -> home` (`confirm_mode='manual'`, empty `tray`, direct `home`).<br>**Internal `2b` (table wait):** `home -> kitchen -> table_1 -> kitchen -> home` (`confirm_mode='table_only'`, auto pickup, unloads undelivered food at kitchen before `home`). | `confirm_mode='manual'` (`2a`) / `confirm_mode='table_only'` (`2b`), `ButlerEngine` timeout events (`FAILED`, direct or kitchen-via home) | `test_scenario_2_kitchen_timeout`, `test_scenario_2_table_timeout` | `2a` Passed (`['kitchen', 'home']`, `status=6`, `final_state=9`, `dist_home=0.170m` post-fix); `2b` Passed (`['kitchen', 'table_1', 'kitchen', 'home']`, `timed_out=['table_1']`, `status=6`, `final_state=9`, `dist_home=0.121m` post-fix). *See Scenario 2 Gap Analysis in Section 3 below.* |
| **Scenario 3 — Two timeout subcases (`3a` / `3b`)** | **Subcase `3a`:** `home -> kitchen -> home`; no kitchen confirm, never visits table, never loads food.<br>**Subcase `3b`:** `home -> kitchen -> table_2 -> kitchen -> home`; manual kitchen confirm accepted, table confirm times out -> unloads `tray` at kitchen before `home`. | `confirm_mode='manual'` (or `'kitchen_only'` for `3a`); `butler_order --scenario 3a` / `--scenario 3b` | `test_scenario_3a_kitchen_timeout`, `test_scenario_3b_table_timeout`, `test_engine_scenario_2_kitchen_timeout`, `test_engine_scenario_3_table_timeout_tray_stays_non_empty` | Pre-fix baseline passed (`3a`: `['kitchen', 'home']`, `final_state=9`; `3b`: `['kitchen', 'table_2', 'kitchen', 'home']`, `timed_out=['table_2']`, `final_state=9`) |
| **Scenario 4 — Cancellation** | **Internal `4a` (while going to table):** `home -> kitchen -> (cancel) -> kitchen -> home`; cancels Nav2 goal, awaits cancel result, unloads `tray` at kitchen.<br>**Internal `4b` (while going to kitchen):** `home -> (cancel) -> home`; cancels Nav2 goal, awaits cancel result, empty `tray` returns direct `home`. | `NavigationClient.cancel_goal()` ([navigation_client.py](../src/butler_core/butler_core/navigation_client.py)) + `CancelTables.srv` + cancel watchdog; `butler_order --scenario 4a` / `4b` | `test_scenario_4a_cancel_going_to_table`, `test_scenario_4b_cancel_going_to_kitchen`, `test_preemptive_cancel_queues_recovery_until_nav_cancel_completes`, `test_engine_scenario_4_cancel_before_pickup` | Pre-fix baseline passed (`4a`: `['kitchen', 'table_1', 'kitchen', 'home']`, `cancelled=['table_1']`, `final_state=8`; `4b`: `['kitchen', 'home']`, `cancelled=['table_1']`, `final_state=8`) |
| **Scenario 5 — Multiple successful orders:** Collect all orders at kitchen, deliver all tables, return home | **Internal `5`:** `home -> kitchen -> table_1 -> table_2 -> table_3 -> home`; empty `tray` skips unnecessary kitchen revisit | Multi-table batch + `confirm_mode='auto'` (or `'manual'` with all confirmed); `butler_order --scenario 5` | `test_scenario_5_multiple_successful_deliveries`, `test_engine_scenario_6_multi_table_all_confirmed` | Pre-fix baseline passed (`['kitchen', 'table_1', 'table_2', 'table_3', 'home']`, `delivered=['table_1', 'table_2', 'table_3']`, `status=4`, `success=True`) |
| **Scenario 6 — Table timeout with remaining deliveries:** Continue to remaining tables, return to kitchen after final table, then home | **Internal `6`:** `home -> kitchen -> table_1 (timeout) -> table_2 (ok) -> table_3 (ok) -> kitchen -> home`; retains `table_1` on `tray` | Per-table `tray` membership + `confirm_mode='table_only'`; `butler_order --scenario 6` | `test_scenario_6_table_timeout_in_multiple_orders` | Pre-fix baseline passed (`['kitchen', 'table_1', 'table_2', 'table_3', 'kitchen', 'home']`, `delivered=['table_2', 'table_3']`, `timed_out=['table_1']`, `success=True`) |
| **Scenario 7 — Cancellation of one table order:** Skip cancelled table, deliver others, return to kitchen before home | **Internal `7`:** `home -> kitchen -> table_1 (ok) -> skip table_2 -> table_3 (ok) -> kitchen -> home`; never navigates to cancelled `table_2` | Partial `CancelTables.srv` + `tray` retains cancelled picked-up order `table_2`; `butler_order --scenario 7` | `test_scenario_7_specific_table_cancellation`, `test_scenario_7_cancel_table2_after_delivering_table1_en_route` | Pre-fix baseline passed (`['kitchen', 'table_1', 'table_3', 'kitchen', 'home']`, `delivered=['table_1', 'table_3']`, `cancelled=['table_2']`, `success=True`) |

---

## 3. Scenario 2 Coverage & Honest Gap Analysis

Passing internal variants `2a` and `2b` does **not** constitute complete, unparameterized equivalence to every possible reading of original Scenario 2 (*"if nobody attends the robot, it waits for confirmation either in the kitchen or at the customer table -> returns home after timeout"*):

1. **Separate `confirm_mode` parameterizations:** In default `manual` mode, an unattended robot times out at the kitchen (`2a`) and never travels onward to a customer table. Testing unattended timeout at `table_1` (`2b`) therefore switches `confirm_mode` to `table_only` (auto-confirming kitchen pickup). Testing manual kitchen approval followed by table timeout is covered separately under Scenario **`3b`** (`manual`).
2. **Kitchen unload leg in `2b`:** Once `2b` picks up food at the kitchen, the food-safety / `tray` invariant forbids going straight `home` with loaded food, so `2b` executes `home -> kitchen -> table_1 -> kitchen -> home` (`timed_out=['table_1']`, `final_state=9`) rather than skipping the kitchen unload.
3. **Single CLI `--timeout` override:** `butler_order --timeout <sec>` writes a positive `confirm_timeout_sec` on `DeliverOrder.Goal`, applying one equal wait duration to both kitchen and table stops when > `0` (whereas per-location `kitchen_timeout_sec` and `table_timeout_sec` YAML defaults are used when `--timeout 0`).
4. **Post-deadlock-fix live Gazebo scope:** After eliminating the `ButlerNode._pub_lock` / `ButlerStateMachine._lock` lock inversion, live headless Gazebo + Nav2 verification completed Scenarios `1`, `2a`, and `2b`, whereas `3a`, `3b`, `4a`, `4b`, `5`, `6`, and `7` rely on the pre-fix full live run plus post-fix automated mock/unit regression (`test_phase5_fast_scenarios.py`, `test_assessment_scenarios.py`, and the 100 Hz lock-inversion stress test).

---

## 4. Startup Readiness Gate & Nav2 Race Elimination

| Requirement | Implementation | Test Verification |
| :--- | :--- | :--- |
| Verify Gazebo running, `butler_robot` spawned, `/clock`, `/odom`, TF (`odom->base_footprint`, `base_footprint->laser_link`, `map->base_footprint`), `/navigate_to_pose` action server, and all 6 Nav2 lifecycle nodes (`map_server`, `amcl`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator` in `PRIMARY_STATE_ACTIVE == 3`) before accepting/executing orders | [readiness_checker.py](../src/butler_core/butler_core/readiness_checker.py) (`NavReadinessMonitor`, `DEFAULT_LIFECYCLE_NODES`, `VALID_READINESS_MODES`), integrated into [butler_node.py](../src/butler_core/butler_core/butler_node.py), [state_machine.py](../src/butler_core/butler_core/state_machine.py), and [navigation_client.py](../src/butler_core/butler_core/navigation_client.py) | `test_readiness_gate_rejects_until_gazebo_spawn_odom_tf_and_lifecycle_ready` in [test_readiness_gate.py](../src/butler_core/test/test_readiness_gate.py); live early-rejection test exited `2` listing inactive lifecycle nodes (`planner_server`, `behavior_server`, `bt_navigator`), then passed after readiness became `True` |
| Human-readable readiness error & retry support in CLI | [order_cli.py](../src/butler_tools/butler_tools/order_cli.py) (`--wait-ready` + clear stderr message), [status_cli.py](../src/butler_tools/butler_tools/status_cli.py) (`--check`) | `test_order_cli_scenario_selection_restores_mode` + live CLI readiness check (`Nav Ready: True`) |

## 5. Gazebo GUI Diagnosis & Hardening

| Requirement | Implementation | Test Verification |
| :--- | :--- | :--- |
| Diagnose desktop GUI invisibility & harden launch scripts | [GAZEBO_GUI_FIX.md](GAZEBO_GUI_FIX.md), [sim.launch.py](../src/butler_gazebo/launch/sim.launch.py) (`QT_X11_NO_MITSHM=1`, `software_gl`, `_check_gui_display`), [navigation.launch.py](../src/butler_navigation/launch/navigation.launch.py), [restaurant_butler.launch.py](../src/butler_bringup/launch/restaurant_butler.launch.py), [status_cli.py](../src/butler_tools/butler_tools/status_cli.py) (`--check`) | `test_launch_files_include_gui_mitshm_and_software_gl_hardening` passes; live `_check_gui_display` & `butler_status --check` detect `wayland_responsive=False`. Desktop visibility itself remains blocked pending Windows-side `wsl --shutdown` |

## 6. Architecture & Project Invariants Preserved

- **Undelivered/delivered `tray` invariant (Invariants 1–7):** Enforced centrally in `ButlerEngine` (`tray = picked up & not yet delivered or unloaded`).
- **FIFO single-writer event queue & stale timer guard (Invariants 8–9):** Handled inside `ButlerStateMachine._event_queue` with generation/session guards (`test_timeout_and_confirm_race_has_single_winner`).
- **Cancel ack wait, watchdog & retry safety (Invariants 10–12):** Handled in `ButlerStateMachine` & `NavigationClient` (`cancel_result_timeout_sec: 5.0`, one-time retry, explicit error freeze on double timeout, single retry on Nav2 abort, never reports delivery without confirmation/policy). Tested in [test_phase6_cancel_watchdog.py](../src/butler_core/test/test_phase6_cancel_watchdog.py) and [test_phase4_robustness.py](../src/butler_core/test/test_phase4_robustness.py).
- **Status QoS & clock resilience:** `/butler/status` and `/butler/tray_status` use `depth=1` `TRANSIENT_LOCAL` QoS plus `STEADY_TIME` periodic publishing ([test_status_clock_resilience.py](../src/butler_core/test/test_status_clock_resilience.py)).
- **Interface & protected-asset preservation:** [DeliverOrder.action](../src/butler_interfaces/action/DeliverOrder.action) and all protected world/map/planter/evidence files are byte-identical to baseline (`sha256sum -c` verified).
