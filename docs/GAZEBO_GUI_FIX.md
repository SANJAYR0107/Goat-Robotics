# Gazebo Classic 11 GUI Visibility Diagnosis & Hardening (WSLg)

## 1. Problem Statement

Under Windows 11 / WSL2 (`Ubuntu 22.04`, ROS 2 Humble), running the full simulation launches `gzserver`, `gzclient`, and `rviz2`, and Ogre initializes an OpenGL render context without crashing, yet no Gazebo Classic 11 or RViz2 window appears on the Windows desktop.

## 2. Diagnostic Evidence & Root Cause

Live X11, Ogre, and WSLg compositor diagnostics established the exact layer where window presentation stopped:

1. **X11 / Xwayland connectivity is healthy inside WSL2:**
   - `DISPLAY=:0` and `WAYLAND_DISPLAY=wayland-0` are exported.
   - `xdpyinfo` connects to `Xwayland` (`v1.24.1.6`) normally.
2. **GPU / Ogre rendering succeeds inside `gzclient`:**
   - `/dev/dxg` is accessible.
   - `~/.gazebo/ogre.log` reports successful creation of `OgreWindow(1)` with `GLXWindow::create used FBConfigID = 355`.
3. **All GUI top-level X11 windows remain unmapped:**
   - `xwininfo -root -tree` showed both `gzclient` (`PID 102790`, window `0x140000d`) and `rviz2` (`PID 102829`, window `0x600011`) stuck in `Map State: IsUnMapped` with `WM_STATE: not found`.
   - A standalone 5-line PyQt5 `QLabel` test window (`0x1600006`) also stayed `IsUnMapped`, proving the block affects every GUI client rather than Gazebo/Ogre alone.
4. **WSLg `Weston WM` compositor in Microsoft's WSLg system distro is deadlocked:**
   - In WSLg Xwayland, window mapping (`SubstructureRedirectMask`) is controlled by `Weston WM` (window `0x200027`), which runs inside Microsoft's isolated WSLg utility container rather than inside the Ubuntu 22.04 rootfs.
   - `/mnt/wslg/weston.log` stopped at:
     `[11:50:44.606] unable to checkDescriptor for 0x5727c7406220`
   - `/mnt/wslg/wlog.log` stopped at:
     `[11:50:44.951] [ERROR][com.freerdp.core.peer] - Incorrect RDP header.` / `peer_recv_pdu() fail`
   - `/mnt/wslg/stderr.log` showed `WSLGd` repeatedly restarting/exiting `msrdc.exe` (`status 0`).
   - Direct Unix-domain handshake (`wl_display.sync()`) to `/mnt/wslg/runtime-dir/wayland-0` timed out (`Wayland recv err: timed out`).

**Root cause:** Microsoft's host/utility-distro `weston` / RDP rail session inside WSLg stopped responding, so X11 map requests from `gzclient`, `rviz2`, and Qt applications never receive `WM_STATE` transitions to `IsViewable`. Because `Weston WM` and `WSLGd` run outside Ubuntu 22.04, no command inside WSL Linux can restart Weston without resetting WSL itself.

## 3. Linux & ROS 2 Fixes Implemented

To make WSLg stalls immediately observable and eliminate MIT-SHM / hardware-GL edge failures when WSLg is healthy:

1. **Gazebo launch hardening ([sim.launch.py](file:///home/sanjay/ros2_ws/src/butler_gazebo/launch/sim.launch.py)):**
   - Injects `QT_X11_NO_MITSHM=1` when `gui:=true`.
   - Adds `software_gl` launch argument (default `'false'`) setting `LIBGL_ALWAYS_SOFTWARE=1` as a Mesa fallback when `true`.
   - Adds `_check_gui_display` `OpaqueFunction` preflight check probing `/mnt/wslg/runtime-dir/wayland-0`; when unresponsive, prints an explicit diagnostic instead of silently waiting with an invisible window:
     `[GUI ERROR] WSLg Weston compositor ... is unresponsive (timed out). Gazebo/RViz windows may stay IsUnMapped until you run "wsl --shutdown" from Windows PowerShell and relaunch.`
2. **Navigation & Bringup forwarding ([navigation.launch.py](file:///home/sanjay/ros2_ws/src/butler_navigation/launch/navigation.launch.py), [restaurant_butler.launch.py](file:///home/sanjay/ros2_ws/src/butler_bringup/launch/restaurant_butler.launch.py)):**
   - Forwards `software_gl` across bringup -> navigation -> Gazebo simulation.
   - Adds `additional_env={'QT_X11_NO_MITSHM': '1'}` to `rviz2`.
3. **One-command runtime GUI & readiness probe ([status_cli.py](file:///home/sanjay/ros2_ws/src/butler_tools/butler_tools/status_cli.py)):**
   - `ros2 run butler_tools butler_status --check` checks `DISPLAY`, tests `/mnt/wslg/runtime-dir/wayland-0` responsiveness (`wayland_responsive`), and inspects Gazebo/RViz X11 window map states.

## 4. Verification Status

- **Automated launch/hardening check:** `test_launch_files_include_gui_mitshm_and_software_gl_hardening` in [test_readiness_gate.py](file:///home/sanjay/ros2_ws/src/butler_core/test/test_readiness_gate.py) passes (`54 passed` in `pytest`).
- **Live WSLg preflight detection:** Verified live via `butler_status --check` (`DISPLAY=:0 wayland_responsive=False Gazebo=no window (headless or starting) RViz=no window (headless or starting)`) and `sim.launch.py` preflight warning.
- **Physical desktop window presentation:** **Not physically verifiable from inside Ubuntu 22.04** while WSLg's external `weston` process is hung, because `wsl --shutdown` must be run from Windows PowerShell (which terminates the Linux session).

## 5. User Recovery Procedure on Windows

When `butler_status --check` reports `wayland_responsive=False` or windows do not appear:

1. Close terminals and run in **Windows PowerShell**:
   ```powershell
   wsl --shutdown
   ```
2. Reopen Ubuntu 22.04 and verify WSLg health before or right after launching:
   ```bash
   cd ~/ros2_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch butler_bringup restaurant_butler.launch.py
   ```
3. In a second terminal, confirm `wayland_responsive=True` and mapped windows:
   ```bash
   cd ~/ros2_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 run butler_tools butler_status --check
   ```
4. If Windows/vGPU OpenGL causes black or glitched rendering even when mapped, relaunch with software OpenGL fallback:
   ```bash
   ros2 launch butler_bringup restaurant_butler.launch.py software_gl:=true
   ```
