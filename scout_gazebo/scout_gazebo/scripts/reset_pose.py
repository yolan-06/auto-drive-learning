#!/usr/bin/env python3
import math

import rclpy
from gazebo_msgs.srv import SetEntityState


def main():
    rclpy.init()
    node = rclpy.create_node('reset_scout_pose')
    try:
        client = node.create_client(SetEntityState, '/gazebo/set_entity_state')
        request = SetEntityState.Request()
        request.state.name = node.declare_parameter('entity_name', 'scout').value
        request.state.reference_frame = 'world'
        position = request.state.pose.position
        position.x = node.declare_parameter('x', 0.0).value
        position.y = node.declare_parameter('y', 0.0).value
        position.z = node.declare_parameter('z', 0.3).value
        yaw = node.declare_parameter('yaw', 0.0).value
        request.state.pose.orientation.z = math.sin(yaw / 2.0)
        request.state.pose.orientation.w = math.cos(yaw / 2.0)
        if not client.wait_for_service(timeout_sec=5.0):
            node.get_logger().error('Gazebo /gazebo/set_entity_state is unavailable')
            return 1
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done() or not future.result().success:
            node.get_logger().error('Gazebo failed to reset the entity pose')
            return 1
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
