#!/usr/bin/env python3
"""Reset the simulated TurtleBot3 without restarting Gazebo.

Press ``r`` anywhere in the Gazebo window, or call ``/reset_robot``:

    ros2 service call /reset_robot std_srvs/srv/Trigger "{}"

The node deletes the robot model from the world and spawns the stock
TurtleBot3 ``model.sdf`` again at the spawn pose, so the pose, odometry and TF
all start from zero while the Gazebo window, RViz and the bridges keep
running.
"""

import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, Twist
from ros_gz_interfaces.msg import Entity, EntityFactory
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from std_msgs.msg import Empty, Int32
from std_srvs.srv import Trigger

# QKeyEvent::key() codes for the "r" key (no shift / shift).
KEY_R = (ord('r'), ord('R'))


class ResetOnKey(Node):
    def __init__(self):
        super().__init__('reset_on_key')

        self.declare_parameter('model_name', 'waffle_pi')
        self.declare_parameter('world', 'tb3_world')
        self.declare_parameter('sdf_file', '')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_z', 0.01)
        self.declare_parameter('cooldown', 1.5)

        self._model = str(self.get_parameter('model_name').value)
        world = str(self.get_parameter('world').value)
        self._cooldown = float(self.get_parameter('cooldown').value)

        self._spawn_pose = Pose()
        self._spawn_pose.position.x = float(self.get_parameter('spawn_x').value)
        self._spawn_pose.position.y = float(self.get_parameter('spawn_y').value)
        self._spawn_pose.position.z = float(self.get_parameter('spawn_z').value)
        self._spawn_pose.orientation.w = 1.0

        # The TurtleBot3 model is an SDF file (URDF is only for RViz/TF), so
        # read the exact same model.sdf that the launch file spawns.
        self._sdf = None
        sdf_file = str(self.get_parameter('sdf_file').value)
        if sdf_file:
            try:
                with open(sdf_file, 'r') as infp:
                    self._sdf = infp.read()
            except OSError as exc:
                self.get_logger().error(f'Cannot read SDF file {sdf_file}: {exc}')

        self._busy = False
        self._last_reset = 0.0

        self.create_subscription(Int32, '/keyboard/keypress', self._on_key, 10)
        # Tell odom_fusion to reinitialize its IMU-based heading after respawn.
        self._reset_event_pub = self.create_publisher(Empty, '/robot_reset', 10)
        # Stop the latched guard command before respawning so the new robot
        # starts at rest.
        self._raw_cmd_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)

        self._delete_client = self.create_client(DeleteEntity, f'/world/{world}/remove')
        self._spawn_client = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.create_service(Trigger, '/reset_robot', self._on_reset_service)

        self.get_logger().info(
            f"Robot reset ready: press 'r' in the Gazebo window (model '{self._model}')."
        )

    # ------------------------------------------------------------------ input
    def _on_key(self, msg):
        if msg.data in KEY_R:
            self._request_reset('key "r"')

    def _on_reset_service(self, request, response):
        started = self._request_reset('service /reset_robot')
        response.success = bool(started)
        response.message = (
            f'Respawning {self._model}' if started else 'Reset already running or not ready'
        )
        return response

    # ------------------------------------------------------------------ reset
    def _request_reset(self, source):
        now = time.monotonic()
        if self._busy:
            self.get_logger().debug(f'Reset from {source} ignored: already in progress')
            return False
        if now - self._last_reset < self._cooldown:
            self.get_logger().debug(f'Reset from {source} ignored: cooling down')
            return False
        if self._sdf is None:
            self.get_logger().warning('sdf_file parameter missing or unreadable, cannot reset')
            return False
        if not self._delete_client.service_is_ready() or not self._spawn_client.service_is_ready():
            self.get_logger().warning('Gazebo remove/create services are not ready')
            return False

        self._busy = True
        self._last_reset = now
        self.get_logger().info(f'Resetting {self._model} ({source})')
        self._raw_cmd_pub.publish(Twist())

        request = DeleteEntity.Request()
        request.entity.name = self._model
        request.entity.type = Entity.MODEL
        future = self._delete_client.call_async(request)
        future.add_done_callback(self._on_deleted)
        return True

    def _on_deleted(self, future):
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - surface as a log message
            self._busy = False
            self.get_logger().error(f'Failed to remove {self._model}: {exc}')
            return

        if not response.success:
            self.get_logger().warning(f'Gazebo could not remove {self._model}; spawning anyway')

        request = SpawnEntity.Request()
        request.entity_factory.name = self._model
        request.entity_factory.sdf = self._sdf
        request.entity_factory.pose = self._spawn_pose
        request.entity_factory.relative_to = 'world'
        self._spawn_client.call_async(request).add_done_callback(self._on_spawned)

    def _on_spawned(self, future):
        self._busy = False
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - surface as a log message
            self.get_logger().error(f'Failed to spawn {self._model}: {exc}')
            return

        if response.success:
            self._reset_event_pub.publish(Empty())
            self.get_logger().info(f'{self._model} is back at the spawn pose (odom reset).')
        else:
            self.get_logger().error(f'Gazebo refused to spawn {self._model}')


def main(args=None):
    rclpy.init(args=args)
    node = ResetOnKey()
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
