#!/usr/bin/env python3
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import NavSatFix


class DemoFix(Node):
    def __init__(self):
        super().__init__('demo_fix')
        default_path = Path(get_package_share_directory('rviz_satellite')) / 'launch' / 'demo.gps'
        path = self.declare_parameter('fix_file', str(default_path)).value
        with open(path) as source:
            fields = yaml.safe_load(source)
        self.fix = NavSatFix()
        set_message_fields(self.fix, fields)
        self.publisher = self.create_publisher(
            NavSatFix, 'gps/fix', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.create_timer(0.5, self.publish_fix)

    def publish_fix(self):
        self.fix.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.fix)


def main():
    rclpy.init()
    node = DemoFix()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
