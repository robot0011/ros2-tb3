#!/usr/bin/env python3
"""Re-seed AMCL at the spawn pose whenever tb3_sim respawns the robot.

``reset_on_key.py`` respawns the robot at the origin and resets odometry, but
a running Nav2 stack would keep its old map pose. This node listens for the
same ``/robot_reset`` event and publishes an initial pose to ``/initialpose``,
so pressing ``r`` while Nav2 is running brings localization back in sync.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import Empty


class ResetLocalization(Node):
    def __init__(self):
        super().__init__('reset_localization')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)
        # Small variance around the known spawn pose.
        self.declare_parameter('cov_xy', 0.01)
        self.declare_parameter('cov_yaw', 0.005)

        self._map_frame = str(self.get_parameter('map_frame').value)
        self._spawn_x = float(self.get_parameter('spawn_x').value)
        self._spawn_y = float(self.get_parameter('spawn_y').value)
        self._spawn_yaw = float(self.get_parameter('spawn_yaw').value)
        self._cov_xy = float(self.get_parameter('cov_xy').value)
        self._cov_yaw = float(self.get_parameter('cov_yaw').value)

        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10
        )
        self.create_subscription(Empty, 'robot_reset', self._on_reset, 10)

        # Give odom_fusion a moment to publish the fresh odom -> base_footprint
        # transform before AMCL converts the map pose using it.
        self._pending_until = 0.0
        self.create_timer(0.05, self._publish_if_pending)
        self.get_logger().info(
            'reset_localization: will re-seed AMCL at the spawn pose on /robot_reset'
        )

    def _on_reset(self, _msg):
        self._pending_until = time.monotonic() + 0.35

    def _publish_if_pending(self):
        if not self._pending_until or time.monotonic() < self._pending_until:
            return
        self._pending_until = 0.0

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self._map_frame
        # Slightly in the past so the lookup uses the fresh odom TF published
        # after the respawn instead of extrapolating past the latest TF sample.
        msg.header.stamp = (
            self.get_clock().now() - rclpy.duration.Duration(seconds=0.1)
        ).to_msg()
        msg.pose.pose.position.x = self._spawn_x
        msg.pose.pose.position.y = self._spawn_y
        msg.pose.pose.orientation.z = math.sin(self._spawn_yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self._spawn_yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = self._cov_xy
        cov[7] = self._cov_xy
        cov[35] = self._cov_yaw
        msg.pose.covariance = cov
        self._initial_pose_pub.publish(msg)
        self.get_logger().info(
            f'reset_localization: AMCL re-seeded at '
            f'({self._spawn_x:.2f}, {self._spawn_y:.2f}, {self._spawn_yaw:.2f})'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ResetLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
