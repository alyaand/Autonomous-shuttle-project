#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseWithCovarianceStamped
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState


class InitialPoseTeleport(Node):
    def __init__(self):
        super().__init__('initialpose_teleport')

        self.declare_parameter('entity_name', 'nift_shuttle')
        self.declare_parameter('service_name', '/set_entity_state')
        self.declare_parameter('teleport_z', 0.0)

        self.entity_name = self.get_parameter('entity_name').value
        self.service_name = self.get_parameter('service_name').value
        self.teleport_z = float(self.get_parameter('teleport_z').value)

        self.clients = {}
        self.active_service_name = None
        self.sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.initial_pose_callback,
            10,
        )

        self.get_logger().info(
            f'Listening on /initialpose and teleporting {self.entity_name} via {self.service_name}'
        )

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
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
        request.state.pose.position.x = msg.pose.pose.position.x
        request.state.pose.position.y = msg.pose.pose.position.y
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

    def _get_available_client(self):
        for service_name in self._candidate_service_names():
            client = self.clients.get(service_name)
            if client is None:
                client = self.create_client(SetEntityState, service_name)
                self.clients[service_name] = client

            if client.wait_for_service(timeout_sec=0.2):
                if self.active_service_name != service_name:
                    self.active_service_name = service_name
                    self.get_logger().info(f'Using Gazebo teleport service {service_name}')
                return client, service_name

        return None, None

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


def main(args=None):
    rclpy.init(args=args)
    node = InitialPoseTeleport()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
