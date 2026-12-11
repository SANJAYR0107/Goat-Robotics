# System Architecture

## 1. Package Dependency Graph

```text
butler_bringup
 ├── butler_navigation (map, locations.yaml, nav2_params.yaml, Nav2 bringup, RViz)
 │    ├── butler_gazebo (restaurant.world, SDF models, sim.launch.py)
 │    │    └── butler_description (URDF/Xacro, diff_drive + ray_sensor plugins)
 └── butler_core (butler_engine, butler_node, state_machine, order_manager, confirmation_manager, navigation_client, mock_nav_server)
      ├── butler_interfaces (DeliverOrder.action, OrderStatus.msg, AddOrder.srv, ConfirmStep.srv, CancelTables.srv)
      └── butler_navigation (locations.yaml, /navigate_to_pose)

butler_tools ──> butler_interfaces (CLI wrappers for action, services, status topic)
```

---

## 2. TF Tree and Sensors

- `map -> odom`: Published by `nav2_amcl` using `/scan` and `/odom` (initialized at `home: x=-4.50, y=-3.60, yaw=0.0`).
- `odom -> base_footprint`: Published by `libgazebo_ros_diff_drive.so` at `50 Hz` from wheel odometry.
- `base_footprint -> base_link`: Static `z = 0.06 m` (`wheel_radius`).
- `base_link -> laser_link`: Static `z = 0.12 m` (`0.18 m` above ground), running `libgazebo_ros_ray_sensor.so` (`360` rays, `10 Hz`, `0.15–12.0 m` on `/scan`).
- `base_link -> left_wheel_link / right_wheel_link`: Continuous joints driven via `/cmd_vel` and published on `/joint_states` by `libgazebo_ros_joint_state_publisher.so`.

---

## 3. Butler State Machine (`butler_core`)

States defined in `butler_interfaces/msg/OrderStatus.msg` and driven by the pure-Python `ButlerEngine` (`butler_engine.py`) behind `ButlerStateMachine`'s single FIFO event queue:

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> GOING_TO_KITCHEN: Order started or added
    GOING_TO_KITCHEN --> GOING_TO_KITCHEN: Nav failed (retry <= 1)
    GOING_TO_KITCHEN --> WAITING_KITCHEN_CONFIRM: Reached kitchen
    GOING_TO_KITCHEN --> RETURNING_HOME: Cancelled or nav exhausted

    WAITING_KITCHEN_CONFIRM --> GOING_TO_TABLE: Pickup confirmed (tray loaded)
    WAITING_KITCHEN_CONFIRM --> RETURNING_HOME: Timeout, reject, or full cancel

    GOING_TO_TABLE --> GOING_TO_TABLE: Nav failed (retry <= 1)
    GOING_TO_TABLE --> WAITING_TABLE_CONFIRM: Reached table
    GOING_TO_TABLE --> GOING_TO_TABLE: Nav exhausted with pending remaining
    GOING_TO_TABLE --> RETURNING_TO_KITCHEN: Cancelled or failed + tray non-empty

    WAITING_TABLE_CONFIRM --> GOING_TO_TABLE: Resolved + pending remains
    WAITING_TABLE_CONFIRM --> RETURNING_TO_KITCHEN: No pending + tray non-empty
    WAITING_TABLE_CONFIRM --> RETURNING_HOME: No pending + tray empty

    RETURNING_TO_KITCHEN --> RETURNING_TO_KITCHEN: Nav failed (retry <= 1)
    RETURNING_TO_KITCHEN --> RETURNING_HOME: Unloaded tray or fallback

    RETURNING_HOME --> RETURNING_HOME: Nav failed (retry <= 1)
    RETURNING_HOME --> COMPLETED: Delivered >= 1 without nav failure
    RETURNING_HOME --> CANCELLED: Full order cancelled
    RETURNING_HOME --> FAILED: Kitchen/all-table timeout or nav failure

    COMPLETED --> IDLE: Reset and auto-start next batch
    CANCELLED --> IDLE: Reset and auto-start next batch
    FAILED --> IDLE: Reset and auto-start next batch
```

### Generic `tray` Invariant & Safety Rules
- **`tray` Invariant:** `tray` holds undelivered tables collected at kitchen pickup. Confirmed table delivery removes only that table; skipped, timed-out, cancelled-after-pickup, or nav-failed tables remain on `tray`. After the last active table, a non-empty `tray` always routes through `RETURNING_TO_KITCHEN` before `RETURNING_HOME`.
- **Batch Cutoff & Queueing:** `/butler/add_order` orders accepted before kitchen pickup confirmation join the current batch; post-pickup orders queue for the next trip and auto-start on return to `IDLE`.
- **Routing & Timeouts:** `table_order_policy` (`"shortest"` via permutation search over `locations.yaml`, or `"received"`), `kitchen_timeout_sec`, `table_timeout_sec`, and `max_nav_retries` are configured in `butler_core/config/butler_params.yaml`.
- **See [docs/design_decisions.md](design_decisions.md)** for the full scenario-to-rule mapping and resolved edge-case decisions.

### Post-Cancel Nav2 Queueing
`NavigationClient` increments an internal goal sequence ID on cancellation and queues any replacement goal (`home`, `kitchen`, or next table) until Nav2's `bt_navigator` finishes canceling the preempted `NavigateToPose` goal, preventing Nav2 goal-abort races.

---

## 4. Timeout, Cancellation, and Action Result Semantics

| Outcome Category | `DeliverOrder.Result.final_state` | `DeliverOrder.Result.success` | ROS Action Status (`wrapped.status`) | Meaning |
| :--- | :--- | :--- | :--- | :--- |
| **Full Delivery** | `STATE_COMPLETED (7)` | `True` | `4 (SUCCEEDED)` | All ordered tables confirmed delivery; robot returned home. |
| **Partial Delivery** | `STATE_COMPLETED (7)` | `True` | `4 (SUCCEEDED)` | At least one table delivered (`delivered_tables` non-empty); remaining cancelled/timed-out tables explicitly reported and undelivered food returned to kitchen before home. |
| **Failure (Timeouts / Nav Fail)** | `STATE_FAILED (9)` | `False` | `6 (ABORTED)` | Zero tables delivered (kitchen timeout, all tables timed out, or navigation aborted); robot still executed safe return (`[kitchen ->] home`). |
| **Cancellation (via `/butler/cancel`)** | `STATE_CANCELLED (8)` | `False` | `4 (SUCCEEDED)` | Order cancelled via service before any delivery; safe return completed. (`rclpy` requires `goal_handle.succeed()` when ROS Action `CancelGoal` was not used.) |
| **Cancellation (via ROS Action `CancelGoal`)** | `STATE_CANCELLED (8)` | `False` | `5 (CANCELED)` | Order cancelled directly on `/butler/deliver_order` action handle; safe return completed. |

**Key Distinction:**
- *Task execution completion* means the robot finished its state machine, honored all food-handling rules, and parked at `home`.
- *Successful delivery* vs *Partial delivery* is distinguished cleanly by checking `len(result.delivered_tables) == len(goal.table_ids)` (and inspecting `cancelled_tables` and `timed_out_tables`).
- *Failure* and *Cancellation* both safely return the robot (via kitchen if carrying food) and set `result.success = False`.
