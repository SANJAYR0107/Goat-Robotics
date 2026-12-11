"""CLI tool to confirm (or reject) kitchen pickup or table delivery."""

import argparse
import sys

from butler_interfaces.srv import ConfirmStep
import rclpy
from rclpy.node import Node


def main(args=None):
    parser = argparse.ArgumentParser(description='Confirm kitchen pickup or table delivery.')
    parser.add_argument(
        '--location',
        default='',
        help=(
            'Optional stop name (kitchen, table_1, table_2, table_3). '
            'Empty confirms active stop.'
        ),
    )
    parser.add_argument(
        '--reject',
        action='store_true',
        help='Reject confirmation instead of accepting.',
    )
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = Node('butler_confirm_cli')
    cli = node.create_client(ConfirmStep, '/butler/confirm')
    if not cli.wait_for_service(timeout_sec=10.0):
        print('ERROR: /butler/confirm service unavailable.', file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    req = ConfirmStep.Request()
    req.location = parsed.location
    req.accept = not parsed.reject

    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut)
    res = fut.result()
    print(f'accepted={res.accepted} | {res.message}')
    rc = 0 if res.accepted else 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
