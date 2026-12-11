# Restaurant Butler Robot — Demo Script (6–7 Minutes)

**Target Duration:** ~6.5 minutes  
**Terminal Layout:**
- **Terminal 1:** Launch stack (`ros2 launch ...`)
- **Terminal 2:** Order & confirmation CLI (`butler_order`, `butler_confirm`, `butler_cancel`)
- **Terminal 3:** Live status monitor (`ros2 run butler_tools butler_status --watch`)

---

## Segment 1 — Robot Description & Sensors (0:00 – 0:50)
**Command (Terminal 1):**
```bash
ros2 launch butler_description display.launch.py
```
**On Screen:**
- RViz2 opens showing `butler_robot` with its mobile base, dual drive wheels, front/rear casters, 2D blue LiDAR puck (`laser_link`), central column, and dual wooden serving trays.
- `joint_state_publisher_gui` sliders rotate `left_wheel_joint` and `right_wheel_joint` in real time.
- Stop with `Ctrl+C`.

---

## Segment 2 — Restaurant Simulation & RViz2 Navigation Stack (0:50 – 1:45)
**Commands:**
```bash
# Terminal 1
ros2 launch butler_bringup restaurant_butler.launch.py confirm_timeout_sec:=10.0

# Terminal 3
ros2 run butler_tools butler_status --watch
```
**On Screen:**
- Gazebo Classic 11 opens showing the `12 m × 10 m` restaurant: Home station (blue pad + charging pylon) in the South-West, Kitchen counter in the North-West, `table_1`, `table_2`, `table_3`, dining divider, and corner planters.
- RViz2 displays the `restaurant_map` occupancy grid, `RobotModel`, red 360° `LaserScan` rays hitting walls and tables, green AMCL particle cloud converged at Home `(-4.50, -3.60)`, and global/local costmaps.
- Terminal 3 prints `state=IDLE(0) ... | Ready for orders at home.`

---

## Segment 3 — Single-Table Delivery & Kitchen/Table Confirmations (1:45 – 2:55)
**Commands (Terminal 2):**
```bash
ros2 run butler_tools butler_order --tables table_1
```
Wait for Terminal 3 / feedback to show `WAITING_KITCHEN_CONFIRM`:
```bash
ros2 run butler_tools butler_confirm --location kitchen
```
Wait for arrival at `table_1` (`WAITING_TABLE_CONFIRM`):
```bash
ros2 run butler_tools butler_confirm --location table_1
```
**On Screen:**
- Nav2 global plan (green) and local plan (orange) guide the robot through the kitchen doorway to `kitchen_counter`.
- Robot pauses at kitchen (`carrying_food=False`) until `butler_confirm --location kitchen` sets `carrying_food=True`.
- Robot navigates to `table_1`, receives confirmation, marks `delivered=['table_1']`, and returns to `home`.
- Action result prints: `success=True final_state=7 delivered=['table_1']`.

---

## Segment 4 — Multi-Table Order (2:55 – 4:10)
**Commands (Terminal 2):**
```bash
ros2 run butler_tools butler_order --tables table_1 table_2 table_3
```
Confirm each stop as the robot arrives:
```bash
ros2 run butler_tools butler_confirm --location kitchen
ros2 run butler_tools butler_confirm --location table_1
ros2 run butler_tools butler_confirm --location table_2
ros2 run butler_tools butler_confirm --location table_3
```
**On Screen:**
- Robot visits Kitchen once, then sequentially delivers to `table_1`, `table_2`, and `table_3`, updating `pending` and `delivered` lists in real time before returning `home`.

---

## Segment 5 — Confirmation Timeout Handling (4:10 – 5:00)
**Commands (Terminal 2):**
```bash
ros2 run butler_tools butler_order --tables table_2 --timeout 5.0
```
Confirm at kitchen only, then **do not** confirm at `table_2`:
```bash
ros2 run butler_tools butler_confirm --location kitchen
```
**On Screen:**
- Robot arrives at `table_2`, `wait_rem` counts down from `5.0 s` to `0.0 s`.
- Because food is on the tray (`carrying_food=True`), state transitions to `RETURNING_TO_KITCHEN` to unload undelivered food, then `RETURNING_HOME`, finishing with `final_state=9 (FAILED)` and `timed_out=['table_2']`.

---

## Segment 6 — Order Cancellation (5:00 – 5:50)
**Commands (Terminal 2):**
```bash
ros2 run butler_tools butler_order --tables table_1
# Confirm kitchen pickup, then cancel while driving toward table_1:
ros2 run butler_tools butler_confirm --location kitchen
ros2 run butler_tools butler_cancel --all
```
**On Screen:**
- Nav2 goal to `table_1` is preempted mid-route; `butler_core` transitions to `RETURNING_TO_KITCHEN` to return the unserved food, then `RETURNING_HOME`, ending in `final_state=8 (CANCELLED)`.

---

## Segment 7 — Dynamic Obstacle Avoidance (5:50 – 6:40)
**Commands (Terminal 2, while robot is en route to `table_3`):**
Spawn a dynamic obstacle box in front of the robot using Gazebo GUI (**Insert / Box**) or ROS 2 service:
```bash
ros2 service call /spawn_entity gazebo_msgs/srv/SpawnEntity "{name: 'demo_box', xml: '<sdf version=\"1.6\"><model name=\"demo_box\"><static>true</static><link name=\"l\"><pose>0 0 0.4 0 0 0</pose><collision name=\"c\"><geometry><box><size>0.6 0.6 0.8</size></box></geometry></collision><visual name=\"v\"><geometry><box><size>0.6 0.6 0.8</size></box></geometry></visual></link></model></sdf>', initial_pose: {position: {x: -2.6, y: -3.2, z: 0.0}}}"
```
Then send a delivery order to `table_3`:
```bash
ros2 run butler_tools butler_order --tables table_3
```
**On Screen:**
- RViz2 `LaserScan` immediately highlights the unmapped obstacle; local and global costmaps inflate around it and Nav2 curves smoothly around the obstacle to reach `table_3`.
