#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class InitialPoseTeleport(Node):
    def __init__(self):
        super().__init__('initialpose_teleport')

        self.declare_parameter('entity_name', 'nift_shuttle')
        self.declare_parameter('service_name', '/set_entity_state')
        self.declare_parameter('teleport_z', 0.0)
        self.declare_parameter('odom_topic', '/ackermann_like_controller/odom')
        self.declare_parameter('tf_publish_period_s', 0.05)

        self.entity_name = self.get_parameter('entity_name').value
        self.service_name = self.get_parameter('service_name').value
        self.teleport_z = float(self.get_parameter('teleport_z').value)
        self.odom_topic = self.get_parameter('odom_topic').value
        self.tf_publish_period_s = float(self.get_parameter('tf_publish_period_s').value)

        self.teleport_clients = {}
        self.active_service_name = None
        self.tf_broadcaster = TransformBroadcaster(self)
        self.map_to_odom_x = 0.0
        self.map_to_odom_y = 0.0
        self.map_to_odom_yaw = 0.0
        self.latest_odom_x = 0.0
        self.latest_odom_y = 0.0
        self.latest_odom_yaw = 0.0
        self.has_odom = False

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            10,
        )
        self.sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.initial_pose_callback,
            10,
        )
        self.tf_timer = self.create_timer(self.tf_publish_period_s, self.publish_map_to_odom_tf)

        self.get_logger().info(
            f'Listening on /initialpose, rebasing map->odom, and teleporting {self.entity_name} '
            f'via {self.service_name}'
        )

    def odom_callback(self, msg: Odometry):
        self.latest_odom_x = msg.pose.pose.position.x
        self.latest_odom_y = msg.pose.pose.position.y
        self.latest_odom_yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
        self.has_odom = True

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        target_x = msg.pose.pose.position.x
        target_y = msg.pose.pose.position.y
        target_yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)

        if self.has_odom:
            self._rebase_map_to_odom(target_x, target_y, target_yaw)
        else:
            self.get_logger().warn(
                f'No odometry yet on {self.odom_topic}; cannot rebase map->odom from /initialpose'
            )

        client, service_name = self._get_available_client()
        if client is None:
            available = [
                name for name, _types in self.get_service_names_and_types()
                if 'set_entity_state' in name or 'set_model_state' in name
            ]
            self.get_logger().warn(
                'No Gazebo state-set service is available; cannot teleport vehicle. '
                f'Tried {[self.service_name, "/gazebo/set_entity_state"]}. '
                f'Currently visible matching services: {available}'
            )
            return

        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = self.entity_name
        request.state.pose.position.x = target_x
        request.state.pose.position.y = target_y
        request.state.pose.position.z = self.teleport_z
        request.state.pose.orientation = msg.pose.pose.orientation
        request.state.reference_frame = 'world'

        future = client.call_async(request)
        future.add_done_callback(self._make_response_callback(msg, service_name))

    def _candidate_service_names(self):
        names = [self.service_name]
        if self.service_name != '/gazebo/set_entity_state':
            names.append('/gazebo/set_entity_state')
        return names

    def _rebase_map_to_odom(self, target_x, target_y, target_yaw):
        yaw_delta = target_yaw - self.latest_odom_yaw
        cos_yaw = math.cos(yaw_delta)
        sin_yaw = math.sin(yaw_delta)

        rotated_odom_x = cos_yaw * self.latest_odom_x - sin_yaw * self.latest_odom_y
        rotated_odom_y = sin_yaw * self.latest_odom_x + cos_yaw * self.latest_odom_y

        self.map_to_odom_x = target_x - rotated_odom_x
        self.map_to_odom_y = target_y - rotated_odom_y
        self.map_to_odom_yaw = yaw_delta

        self.get_logger().info(
            'Rebased map->odom from /initialpose: '
            f'tx={self.map_to_odom_x:.3f}, ty={self.map_to_odom_y:.3f}, '
            f'yaw={self.map_to_odom_yaw:.3f} rad'
        )

    def _get_available_client(self):
        for service_name in self._candidate_service_names():
            client = self.teleport_clients.get(service_name)
            if client is None:
                client = self.create_client(SetEntityState, service_name)
                self.teleport_clients[service_name] = client

            if client.wait_for_service(timeout_sec=0.2):
                if self.active_service_name != service_name:
                    self.active_service_name = service_name
                    self.get_logger().info(f'Using Gazebo teleport service {service_name}')
                return client, service_name

        return None, None

    def publish_map_to_odom_tf(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.translation.x = self.map_to_odom_x
        transform.transform.translation.y = self.map_to_odom_y
        transform.transform.translation.z = 0.0
        transform.transform.rotation = self._quaternion_from_yaw(self.map_to_odom_yaw)
        self.tf_broadcaster.sendTransform(transform)

    def _make_response_callback(self, msg: PoseWithCovarianceStamped, service_name: str):
        def _callback(future):
            try:
                response = future.result()
            except Exception as exc:
                self.get_logger().error(f'Failed to teleport vehicle: {exc}')
                return

            if response.success:
                self.get_logger().info(
                    'Teleported vehicle to '
                    f'x={msg.pose.pose.position.x:.3f}, '
                    f'y={msg.pose.pose.position.y:.3f} '
                    f'via {service_name}'
                )
            else:
                self.get_logger().warn(f'Gazebo rejected teleport request: {response.status_message}')

        return _callback

    def _yaw_from_quaternion(self, quat):
        return math.atan2(
            2.0 * (quat.w * quat.z + quat.x * quat.y),
            1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z),
        )

    def _quaternion_from_yaw(self, yaw):
        half_yaw = 0.5 * yaw
        quat = TransformStamped().transform.rotation
        quat.x = 0.0
        quat.y = 0.0
        quat.z = math.sin(half_yaw)
        quat.w = math.cos(half_yaw)
        return quat


def main(args=None):
    rclpy.init(args=args)
    node = InitialPoseTeleport()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
