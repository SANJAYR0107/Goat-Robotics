"""CLI tool to cancel specific tables or the full active order."""

import argparse
import sys

from butler_interfaces.srv import CancelTables
import rclpy
from rclpy.node import Node


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Cancel selected tables or the complete active order.'
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        '--tables',
        nargs='+',
        help='Specific table IDs to cancel, e.g. --tables table_2',
    )
    group.add_argument(
        '--all',
        action='store_true',
        help='Cancel the entire active order.',
    )
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = Node('butler_cancel_cli')
    cli = node.create_client(CancelTables, '/butler/cancel')
    if not cli.wait_for_service(timeout_sec=10.0):
        print('ERROR: /butler/cancel service unavailable.', file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    req = CancelTables.Request()
    req.table_ids = [] if parsed.all else list(parsed.tables)

    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut)
    res = fut.result()
    print(f'accepted={res.accepted} cancelled_tables={list(res.cancelled_tables)} | {res.message}')
    rc = 0 if res.accepted else 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
