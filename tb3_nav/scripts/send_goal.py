#!/usr/bin/env python3
"""Send a NavigateToPose goal to Nav2 in the map frame.

Usage:
  ros2 run tb3_nav send_goal.py X Y [YAW]
  ros2 run tb3_nav send_goal.py 2.0 2.0
  ros2 run tb3_nav send_goal.py 2.0 2.0 1.57
  ros2 run tb3_nav send_goal.py 2.0 2.0 --yaw 1.57
  ros2 run tb3_nav send_goal.py 2.0 2.0 --timeout 60

X and Y are metres in the map frame; YAW is radians (default 0 = facing +x).
Exit codes: 0 succeeded, 1 rejected/unavailable, 2 failed, 3 cancelled/timeout.
"""

import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class GoalSender(Node):
    def __init__(self):
        super().__init__('send_goal')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description='Send a NavigateToPose goal to Nav2 (map frame, metres/radians).'
    )
    parser.add_argument('x', type=float, help='goal x in map frame (m)')
    parser.add_argument('y', type=float, help='goal y in map frame (m)')
    parser.add_argument(
        'yaw_pos', type=float, nargs='?', default=None,
        help='optional goal yaw in radians (same as --yaw)',
    )
    parser.add_argument('--yaw', type=float, default=0.0, help='goal yaw in radians (default 0)')
    parser.add_argument(
        '--timeout', type=float, default=0.0,
        help='cancel the goal after this many seconds (0 = wait forever)',
    )
    parser.add_argument(
        '--server-timeout', type=float, default=10.0,
        help='seconds to wait for the navigate_to_pose action server (default 10)',
    )
    args = parser.parse_args(argv)
    if args.yaw_pos is not None:
        if args.yaw != 0.0:
            parser.error('provide yaw either as positional argument or --yaw, not both')
        args.yaw = args.yaw_pos
    return args


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)

    rclpy.init()
    node = GoalSender()

    if not node.client.wait_for_server(timeout_sec=args.server_timeout):
        print(
            'navigate_to_pose action server is not available. Is nav.launch.py running?',
            file=sys.stderr,
        )
        node.destroy_node()
        rclpy.shutdown()
        return 1

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = args.x
    goal.pose.pose.position.y = args.y
    goal.pose.pose.position.z = 0.0
    goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)

    last_log = 0.0

    def on_feedback(feedback_msg):
        nonlocal last_log
        now = time.monotonic()
        if now - last_log < 1.0:
            return
        last_log = now
        fb = feedback_msg.feedback
        dist = getattr(fb, 'distance_remaining', float('nan'))
        rec = getattr(fb, 'number_of_recoveries', 0)
        print(
            f'  feedback: distance_remaining={dist:.2f} m, recoveries={rec}',
            flush=True,
        )

    print(
        f'Sending NavigateToPose goal: x={args.x:.2f} y={args.y:.2f} yaw={args.yaw:.2f} rad',
        flush=True,
    )
    send_future = node.client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, send_future)
    goal_handle = send_future.result()

    if goal_handle is None or not goal_handle.accepted:
        print('Goal rejected by Nav2.', file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print(
        f'Goal accepted (id={bytes(goal_handle.goal_id.uuid).hex()[:12]})', flush=True
    )

    result_future = goal_handle.get_result_async()
    deadline = time.monotonic() + args.timeout if args.timeout > 0.0 else None
    timed_out = False
    while not result_future.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if deadline is not None and time.monotonic() > deadline:
            timed_out = True
            print(f'Goal timed out after {args.timeout:.1f} s, cancelling...', flush=True)
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=2.0)
            break

    if timed_out:
        print('Goal cancelled (timeout).', file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 3

    result = result_future.result()
    status = result.status
    status_names = {
        GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
        GoalStatus.STATUS_ABORTED: 'ABORTED',
        GoalStatus.STATUS_CANCELED: 'CANCELED',
        GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    }
    status_name = status_names.get(status, str(status))

    if status == GoalStatus.STATUS_SUCCEEDED:
        print('Goal finished with status: SUCCEEDED')
        code = 0
    elif status == GoalStatus.STATUS_CANCELED:
        print('Goal finished with status: CANCELED', file=sys.stderr)
        code = 3
    else:
        error_code = getattr(result.result, 'error_code', 0)
        print(f'Goal finished with status: {status_name} (error_code={error_code})', file=sys.stderr)
        code = 2

    node.destroy_node()
    rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
