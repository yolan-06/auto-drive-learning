#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import NavSatFix


class ReferenceOrigin(Node):
    def __init__(self):
        super().__init__('path_client')
        self.origin = NavSatFix()
        self.origin.latitude = self.declare_parameter('ori_lat', 31.027566418088327).value
        self.origin.longitude = self.declare_parameter('ori_lon', 121.44104414639337).value
        self.origin.altitude = self.declare_parameter('ori_alt', 15.90359878540039).value
        self.publisher = self.create_publisher(
            NavSatFix, 'ref_map_wgs84', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.create_timer(0.1, self.publish_origin)

    def publish_origin(self):
        self.origin.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.origin)


def main():
    rclpy.init()
    node = ReferenceOrigin()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
