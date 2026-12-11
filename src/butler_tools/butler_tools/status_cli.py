"""CLI tool to inspect, check readiness/GUI health, or watch /butler/status."""

import argparse
import json
import os
import socket
import struct
import subprocess
import sys
import time

from butler_interfaces.msg import OrderStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def format_status(msg: OrderStatus) -> str:
    return (
        f'state={msg.state_name}({msg.state}) target="{msg.current_target}" '
        f'carrying_food={msg.carrying_food} wait_rem={msg.remaining_wait_sec:.1f}s '
        f'ordered={list(msg.ordered_tables)} pending={list(msg.pending_tables)} '
        f'delivered={list(msg.delivered_tables)} cancelled={list(msg.cancelled_tables)} '
        f'timed_out={list(msg.timed_out_tables)} | {msg.detail}'
    )


def _check_wslg_and_x11():
    info = {
        'display': os.environ.get('DISPLAY', ''),
        'wayland_display': os.environ.get('WAYLAND_DISPLAY', ''),
        'wayland_responsive': None,
        'gazebo_window_state': 'not checked',
        'rviz_window_state': 'not checked',
    }
    wl_sock = '/mnt/wslg/runtime-dir/wayland-0'
    if os.path.exists(wl_sock):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(0.5)
        try:
            sock.connect(wl_sock)
            sock.sendall(struct.pack('III', 1, (12 << 16) | 1, 2))
            info['wayland_responsive'] = bool(sock.recv(1024))
        except OSError:
            info['wayland_responsive'] = False
        finally:
            sock.close()

    if info['display']:
        try:
            tree = subprocess.check_output(
                ['xwininfo', '-root', '-tree'],
                stderr=subprocess.STDOUT,
                text=True,
                timeout=2.0,
            )
            for label, key in (
                ('"Gazebo"', 'gazebo_window_state'),
                ('"nav2.rviz', 'rviz_window_state'),
            ):
                win_id = None
                for line in tree.splitlines():
                    if label in line:
                        win_id = line.strip().split()[0]
                        break
                if win_id is None:
                    info[key] = 'no window (headless or starting)'
                else:
                    stats = subprocess.check_output(
                        ['xwininfo', '-id', win_id, '-stats'],
                        stderr=subprocess.STDOUT,
                        text=True,
                        timeout=2.0,
                    )
                    map_state = 'unknown'
                    for sline in stats.splitlines():
                        if 'Map State:' in sline:
                            map_state = sline.split('Map State:', 1)[1].strip()
                            break
                    info[key] = f'{win_id} ({map_state})'
        except Exception as exc:
            info['gazebo_window_state'] = f'X11 query failed: {exc}'
    return info


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Inspect, verify readiness/GUI, or watch Restaurant Butler status.'
    )
    parser.add_argument(
        '--watch', action='store_true', help='Continuously stream status updates.'
    )
    parser.add_argument(
        '--check',
        action='store_true',
        help='Check full simulation/Nav2 readiness and WSLg/X11 GUI visibility.',
    )
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = Node('butler_status_cli')
    last = [None]
    received = [False]
    latest_tray = [None]

    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    def cb(msg: OrderStatus):
        received[0] = True
        line = format_status(msg)
        if parsed.check or not parsed.watch or line != last[0]:
            last[0] = line
            if not parsed.check:
                print(line, flush=True)

    def tray_cb(msg: String):
        try:
            latest_tray[0] = json.loads(msg.data)
        except Exception:
            pass

    node.create_subscription(OrderStatus, '/butler/status', cb, qos)
    node.create_subscription(String, '/butler/tray_status', tray_cb, qos)

    if parsed.watch:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
    elif parsed.check:
        deadline = time.time() + 5.0
        while time.time() < deadline and (not received[0] or latest_tray[0] is None):
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.02)
        if not received[0]:
            print('ERROR: No /butler/status message received within 5s.', file=sys.stderr)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        tray = latest_tray[0] or {}
        nav_ready = tray.get('nav_ready', True)
        reasons = tray.get('nav_not_ready_reasons', [])
        gui = _check_wslg_and_x11()
        print(
            f'Butler State: state={tray.get("state_name", "UNKNOWN")}({tray.get("state", "?")}) '
            f'target="{tray.get("current_target", "")}" '
            f'carrying_food={tray.get("carrying_food", False)} | {tray.get("detail", "")}'
        )
        print(f'Nav Ready:    {nav_ready}')
        if reasons:
            print('Missing Checks:')
            for r in reasons:
                print(f'  - {r}')
        print(
            f'GUI Check:    DISPLAY={gui["display"]} '
            f'wayland_responsive={gui["wayland_responsive"]} '
            f'Gazebo={gui["gazebo_window_state"]} '
            f'RViz={gui["rviz_window_state"]}'
        )
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0 if nav_ready else 2)
    else:
        deadline = time.time() + 5.0
        while time.time() < deadline and not received[0]:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not received[0]:
            print('ERROR: No /butler/status message received within 5s.', file=sys.stderr)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
