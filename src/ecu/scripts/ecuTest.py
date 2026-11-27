#!/usr/bin/env python3
import rclpy
from can_msgs.msg import Ecu
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class EcuTest(Node):
    def __init__(self):
        super().__init__('ecu_test')
        self.command = Ecu()
        self.command.shift = self.declare_parameter('shift', 1).value
        self.command.steer = self.declare_parameter('steer', 20.0).value
        self.publisher = self.create_publisher(Ecu, 'ecu', 5)
        self.create_timer(0.1, self.publish_command)

    def publish_command(self):
        self.command.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.command)


def main():
    rclpy.init()
    node = EcuTest()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
