# Installation & Setup Guide

## 1. Prerequisites
- Ubuntu 22.04 LTS (Jammy)
- ROS 2 Humble Desktop (`ros-humble-desktop`)
- Gazebo Classic 11 (`gazebo` 11.10+, `ros-humble-gazebo-ros-pkgs`)
- Nav2 (`ros-humble-navigation2`, `ros-humble-nav2-bringup`)
- Xacro & State Publishers (`ros-humble-xacro`, `ros-humble-robot-state-publisher`, `ros-humble-joint-state-publisher`, `ros-humble-joint-state-publisher-gui`)
- Python 3.10 packages (`python3-yaml`, `python3-pytest`)

Verify required system packages on Ubuntu 22.04:
```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  python3-colcon-common-extensions \
  python3-yaml \
  python3-pytest
```

## 2. Build Workspace
```bash
cd /home/sanjay/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source /home/sanjay/ros2_ws/install/setup.bash
```

Add workspace sourcing to `~/.bashrc` (already configured on this machine):
```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
```

## 3. Verify Installation
```bash
# Unit tests
python3 -m pytest -v /home/sanjay/ros2_ws/src/butler_core/test/test_state_machine.py

# URDF visualization
ros2 launch butler_description display.launch.py

# Full simulation + Nav2 + Butler stack
ros2 launch butler_bringup restaurant_butler.launch.py
```
