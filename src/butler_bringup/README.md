# butler_bringup

Single-command launch for the complete Restaurant Butler Robot system (Gazebo Classic 11, `butler_description`, Nav2, RViz2, and `butler_core`).

```bash
ros2 launch butler_bringup restaurant_butler.launch.py
```

Headless simulation (no Gazebo GUI / no RViz):
```bash
ros2 launch butler_bringup restaurant_butler.launch.py gazebo_gui:=false use_rviz:=false
```
