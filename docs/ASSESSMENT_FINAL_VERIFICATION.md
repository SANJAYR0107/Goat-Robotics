# Final Assessment Verification Report

## 1. Build, Test, Static Checks & Protected Baseline

All workspace verification gates below reflect the full 10-variant live run snapshot *(later `butler_navigation`, `butler_tools`, readiness, and deadlock stress tests expanded the current automated suite — see [README Testing](../README.md#-testing))*:

| Check | Exact Outcome | Details |
| :--- | :--- | :--- |
| `colcon build --symlink-install` | **PASS** (`BUILD_RC=0`) | `Summary: 7 packages finished [11.3s]` (`butler_interfaces`, `butler_description`, `butler_gazebo`, `butler_navigation`, `butler_core`, `butler_tools`, `butler_bringup`) |
| `python3 -m compileall -q` | **PASS** (`COMP_RC=0`) | Zero Python bytecode syntax errors |
| `colcon test` | **PASS** (`CT_RC=0`) | `Summary: 7 packages finished [39.8s]` |
| `colcon test-result --all --verbose` | **PASS** (`CTR_RC=0`) | `54 tests, 0 errors, 0 failures, 0 skipped` |
| `python3 -m pytest -v src/butler_core/test/` | **PASS** (`PYTEST_RC=0`) | `54 passed in 34.64s` across 10 test modules |
| `ament_flake8` | **PASS** (`FLAKE_RC=0`) | `32 files checked / No problems found` |
| `ament_xmllint` | **PASS** (`XML_RC=0`) | `15` package XML, Xacro, SDF, and `.world` files valid / `No problems found` |
| Launch syntax (`--show-args`) | **PASS** (`LAUNCH_RC=0`) | Checked `restaurant_butler.launch.py`, `navigation.launch.py`, `sim.launch.py`, `display.launch.py` |
| Protected baseline (`sha256sum -c`) | **PASS** (exit `0`) | All 10 protected files (`evidence/*`, `restaurant.world`, `planter_box/*`, `restaurant_map.*`) reported `OK` |
| Repository hygiene | **Verified** | `NO_GIT_REPO`, zero residual `gzserver`/`gzclient`/`rviz2`/Nav2/`butler_node` processes |

## 2. Live Startup Readiness Gate Verification (Gazebo Classic 11 + Nav2)

- **Early submission before Nav2 activation:**
  - `ros2 run butler_tools butler_order --scenario 1` exited with code `2`:
    ```text
    ORDER REJECTED: Simulation/Nav2 navigation is not ready yet:
      - Nav2 lifecycle not active: planner_server(inactive), behavior_server(inactive), bt_navigator(inactive)
    Wait for startup to complete, check "ros2 run butler_tools butler_status --check", and retry.
    ```
- **Readiness verification after full startup (`butler_status --check`):**
  ```text
  Butler State: state=IDLE(0) target="" carrying_food=False | Ready for orders at home.
  Nav Ready:    True
  GUI Check:    DISPLAY=:0 wayland_responsive=False Gazebo=no window (headless or starting) RViz=no window (headless or starting)
  ```

## 3. Live Physical Gazebo Classic 11 + Nav2 Verification (7 Assessment Scenarios via 10 Internal Runs)

Executed against real `gzserver`, robot diff-drive kinematics, `/scan` LiDAR, `amcl`, `map_server`, and full Nav2 stack (`controller_server`, `planner_server`, `behavior_server`, `bt_navigator`) launched headless (`gazebo_gui:=false use_rviz:=false`).

> **Scope Note (Historical Pre-Fix Baseline vs. Post-Deadlock-Fix Re-Runs):**
> The full 10-variant telemetry below was recorded before the `ButlerNode._pub_lock` / `ButlerStateMachine._lock` lock-inversion fix. After that fix, live headless re-runs completed cleanly for **Scenarios `1` (`dist_home=0.175 m`), `2a` (`dist_home=0.170 m`), and `2b` (`dist_home=0.121 m`)** with zero hangs, alongside the post-fix automated regression suite. Live post-fix re-execution of `3a..7` was superseded before completion, so `3a..7` reflect the pre-fix live baseline plus current mock/unit suites.

### Assessment Mapping Reference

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

### Scenario 1 — Normal Delivery (Internal ID: `1`)
- **Nav goal sequence:** `['kitchen', 'table_1', 'home']`
- **Physical movement & AMCL poses:** Reached `table_1` `(-0.690, 2.698, yaw=0.35)` `err=0.174m` -> returned `home` `(-4.426, -3.501, yaw=-0.20)` `err=0.123m`
- **Confirmations / Cancellations:** Automatic pickup & delivery (no manual confirmations needed) / None
- **Tray transitions:** `('IDLE', '', [], False)` -> `('GOING_TO_KITCHEN', 'kitchen', [], False)` -> `('GOING_TO_TABLE', 'table_1', ['table_1'], True)` -> `('RETURNING_HOME', 'home', [], False)` -> `('COMPLETED', 'home', [], False)` -> `('IDLE', '', [], False)`
- **Tables:** `delivered=['table_1']`, `cancelled=[]`, `timed_out=[]`
- **Final pose & distance to home:** `(-4.426, -3.501, -0.196)` (`dist_to_home=0.123m`)
- **Final action result:** `status=4 success=True final_state=7`

### Scenario 2 — Confirmation Timeout (Internal Variants `2a` + `2b`)

> **Gap Note:** Internal variants `2a` (`confirm_mode='manual'`) and `2b` (`confirm_mode='table_only'`) verify kitchen-wait timeout and table-wait timeout under two separate parameter presets; `2b` auto-collects food at the kitchen and therefore unloads via `kitchen` before returning `home`. See [ASSESSMENT_REQUIREMENTS_TRACEABILITY.md](ASSESSMENT_REQUIREMENTS_TRACEABILITY.md) Section 3.

#### Internal Execution `2a` — Kitchen Confirmation Timeout
- **Nav goal sequence:** `['kitchen', 'home']`
- **Physical movement & AMCL poses:** Reached `kitchen` `(-3.342, 3.148, yaw=2.90)` `err=0.163m` -> returned `home` `(-4.336, -3.573, yaw=-0.26)` `err=0.166m`
- **Confirmations / Cancellations:** Timeout `3.0s` at `kitchen` / None
- **Tray transitions:** Stays `([], False)` throughout (no food collected without kitchen confirmation)
- **Tables:** `delivered=[]`, `cancelled=[]`, `timed_out=[]`
- **Final pose & distance to home:** `(-4.336, -3.573, -0.259)` (`dist_to_home=0.166m`)
- **Final action result:** `status=6 success=False final_state=9`

#### Internal Execution `2b` — Table Confirmation Timeout (Auto Kitchen Pickup)
- **Nav goal sequence:** `['kitchen', 'table_1', 'kitchen', 'home']`
- **Physical movement & AMCL poses:** Auto pickup at `kitchen` -> reached `table_1` `(-0.656, 2.690, yaw=0.23)` `err=0.152m` -> returned `kitchen` `(-3.288, 3.180, yaw=2.81)` `err=0.164m` -> returned `home` `(-4.424, -3.456, yaw=-0.30)` `err=0.162m`
- **Confirmations / Cancellations:** Auto kitchen pickup, timeout `3.0s` at `table_1` / None
- **Tray transitions:** Loaded `(['table_1'], True)` leaving kitchen -> retained `['table_1']` during `WAITING_TABLE_CONFIRM` and `RETURNING_TO_KITCHEN` -> unloaded `([], False)` entering `RETURNING_HOME`
- **Tables:** `delivered=[]`, `cancelled=[]`, `timed_out=['table_1']`
- **Final pose & distance to home:** `(-4.424, -3.456, -0.304)` (`dist_to_home=0.162m`)
- **Final action result:** `status=6 success=False final_state=9`

### Scenario 3 — Timeout Subcases (`3a` and `3b`)

#### Subcase `3a` — Kitchen Timeout After Reaching Kitchen (Internal ID: `3a`)
- **Nav goal sequence:** `['kitchen', 'home']`
- **Physical movement & AMCL poses:** Reached `kitchen` `(-3.313, 3.203, yaw=2.84)` `err=0.130m` -> returned `home` `(-4.401, -3.483, yaw=-0.30)` `err=0.153m`
- **Confirmations / Cancellations:** Timeout `3.0s` at `kitchen` / None
- **Tray transitions:** Stays `([], False)` throughout (`table_1` never visited)
- **Tables:** `delivered=[]`, `cancelled=[]`, `timed_out=[]`
- **Final pose & distance to home:** `(-4.401, -3.483, -0.299)` (`dist_to_home=0.153m`)
- **Final action result:** `status=6 success=False final_state=9`

#### Subcase `3b` — Table Timeout After Receiving Food (Internal ID: `3b`)
- **Nav goal sequence:** `['kitchen', 'table_2', 'kitchen', 'home']`
- **Physical movement & AMCL poses:** Reached `kitchen` `(-3.326, 3.141, yaw=2.82)` `err=0.176m` -> reached `table_2` `(2.309, 0.301, yaw=-0.26)` `err=0.174m` -> returned `kitchen` `(-3.328, 3.220, yaw=2.90)` `err=0.108m` -> returned `home` `(-4.353, -3.638, yaw=-0.30)` `err=0.152m`
- **Confirmations / Cancellations:** Confirmed at `kitchen`, timed out at `table_2` / None
- **Tray transitions:** `(['table_2'], True)` held across `GOING_TO_TABLE`, `WAITING_TABLE_CONFIRM`, `RETURNING_TO_KITCHEN`, unloaded before `RETURNING_HOME`
- **Tables:** `delivered=[]`, `cancelled=[]`, `timed_out=['table_2']`
- **Final pose & distance to home:** `(-4.353, -3.638, -0.304)` (`dist_to_home=0.152m`)
- **Final action result:** `status=6 success=False final_state=9`

### Scenario 4 — Cancellation (Internal Variants `4a` + `4b`)

#### Internal Execution `4a` — Cancel En Route to Table
- **Nav goal sequence:** `['kitchen', 'table_1', 'kitchen', 'home']` (`table_1` goal preemptively cancelled en route after waiting for Nav2 cancel ack)
- **Physical movement & AMCL poses:** Reached `kitchen` -> diverted mid-leg -> returned `kitchen` `(-3.140, 3.204, yaw=2.81)` `err=0.277m` -> returned `home` `(-4.414, -3.473, yaw=-0.30)` `err=0.153m`
- **Confirmations / Cancellations:** Auto kitchen pickup / Full order cancellation accepted (`cancelled_tables=['table_1']`)
- **Tray transitions:** Loaded `(['table_1'], True)` leaving kitchen -> retained `['table_1']` during `RETURNING_TO_KITCHEN` -> unloaded `([], False)` before `RETURNING_HOME`
- **Tables:** `delivered=[]`, `cancelled=['table_1']`, `timed_out=[]`
- **Final pose & distance to home:** `(-4.414, -3.473, -0.301)` (`dist_to_home=0.153m`)
- **Final action result:** `status=4 success=False final_state=8`

#### Internal Execution `4b` — Cancel En Route to Kitchen
- **Nav goal sequence:** `['kitchen', 'home']` (`kitchen` goal preemptively cancelled en route after waiting for Nav2 cancel ack)
- **Physical movement & AMCL poses:** Mid-leg to kitchen `(-3.783, -1.958, yaw=1.45)` `err_to_home=1.792m` -> returned `home` `(-4.457, -3.454, yaw=-0.23)` `err=0.152m`
- **Confirmations / Cancellations:** None / Full order cancellation accepted (`cancelled_tables=['table_1']`)
- **Tray transitions:** Stays `([], False)` throughout (`RETURNING_HOME` directly)
- **Tables:** `delivered=[]`, `cancelled=['table_1']`, `timed_out=[]`
- **Final pose & distance to home:** `(-4.457, -3.454, -0.228)` (`dist_to_home=0.152m`)
- **Final action result:** `status=4 success=False final_state=8`

### Scenario 5 — Multiple Successful Orders (`table_1`, `table_2`, `table_3`) (Internal ID: `5`)
- **Nav goal sequence:** `['kitchen', 'table_1', 'table_2', 'table_3', 'home']` (no unnecessary return to kitchen)
- **Physical movement & AMCL poses:** Visited all 3 tables sequentially -> departed `table_3` `(-0.494, -2.645, yaw=-0.32)` `err=0.165m` -> returned direct `home` `(-4.382, -3.540, yaw=-0.19)` `err=0.132m`
- **Confirmations / Cancellations:** Automatic pickup and deliveries across all 3 tables / None
- **Tray transitions:** `['table_1', 'table_2', 'table_3']` -> `['table_2', 'table_3']` -> `['table_3']` -> `([], False)` directly into `RETURNING_HOME`
- **Tables:** `delivered=['table_1', 'table_2', 'table_3']`, `cancelled=[]`, `timed_out=[]`
- **Final pose & distance to home:** `(-4.382, -3.540, -0.193)` (`dist_to_home=0.132m`)
- **Final action result:** `status=4 success=True final_state=7`

### Scenario 6 — Table Timeout with Remaining Deliveries (`table_1` timeout, `table_2` & `table_3` delivered) (Internal ID: `6`)
- **Nav goal sequence:** `['kitchen', 'table_1', 'table_2', 'table_3', 'kitchen', 'home']`
- **Physical movement & AMCL poses:** `table_1` `(-0.659, 2.702, yaw=0.19)` `err=0.147m` -> `table_2` `(2.340, 0.306, yaw=-0.26)` `err=0.153m` -> `table_3` `(-0.522, -2.631, yaw=-0.28)` `err=0.171m` -> `kitchen` `(-3.271, 3.165, yaw=2.82)` `err=0.187m` -> `home` `(-4.388, -3.487, yaw=-0.20)` `err=0.160m`
- **Confirmations / Cancellations:** Omitted `table_1`, confirmed `table_2` & `table_3` / None
- **Tray transitions:** `['table_1', 'table_2', 'table_3']` -> after `table_2` confirm: `['table_1', 'table_3']` -> after `table_3` confirm: `['table_1']` -> `RETURNING_TO_KITCHEN` (`['table_1']`) -> unloaded `([], False)` into `RETURNING_HOME`
- **Tables:** `delivered=['table_2', 'table_3']`, `cancelled=[]`, `timed_out=['table_1']`
- **Final pose & distance to home:** `(-4.388, -3.487, -0.196)` (`dist_to_home=0.160m`)
- **Final action result:** `status=4 success=True final_state=7`

### Scenario 7 — Cancellation of One Table Order (`table_2` cancelled, `table_1` & `table_3` delivered) (Internal ID: `7`)
- **Nav goal sequence:** `['kitchen', 'table_1', 'table_3', 'kitchen', 'home']` (`table_2` skipped completely)
- **Physical movement & AMCL poses:** `table_1` `(-0.688, 2.695, yaw=0.19)` `err=0.173m` -> `table_3` `(-0.481, -2.645, yaw=-0.31)` `err=0.170m` -> `kitchen` `(-3.302, 3.198, yaw=2.92)` `err=0.141m` -> `home` `(-4.434, -3.492, yaw=-0.27)` `err=0.127m`
- **Confirmations / Cancellations:** Confirmed `table_1` & `table_3` / Cancelled `table_2` (`accepted=True cancelled_tables=['table_2']`)
- **Tray transitions:** `['table_1', 'table_2', 'table_3']` -> after cancel & `table_1` confirm: `['table_2', 'table_3']` -> after `table_3` confirm: `['table_2']` -> `RETURNING_TO_KITCHEN` (`['table_2']`) -> unloaded `([], False)` into `RETURNING_HOME`
- **Tables:** `delivered=['table_1', 'table_3']`, `cancelled=['table_2']`, `timed_out=[]`
- **Final pose & distance to home:** `(-4.434, -3.492, -0.267)` (`dist_to_home=0.127m`)
- **Final action result:** `status=4 success=True final_state=7`

## 4. What Could Not Be Physically Verified Here

- **Windows desktop window rendering via WSLg:** Although `gzclient`, `rviz2`, and Ogre GLX (`FBConfigID = 355`) launch and create X11 windows cleanly, physical presentation on the Windows desktop stays hidden (`IsUnMapped`, `wayland_responsive=False`) until the user runs `wsl --shutdown` in Windows PowerShell to restart Microsoft's WSLg `weston` compositor. See [GAZEBO_GUI_FIX.md](GAZEBO_GUI_FIX.md).
