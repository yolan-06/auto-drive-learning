#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class TrackingBridge(Node):
    def __init__(self):
        super().__init__('tracking_bridge')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        pose_topic = self.declare_parameter('pose_topic', 'gnss_pose').value
        self.pose_pub = self.create_publisher(PoseStamped, pose_topic, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, 'twist_raw', self.on_twist, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.last_command = None
        self.create_timer(0.1, self.check_timeout)

    def on_twist(self, message):
        if math.isfinite(message.twist.linear.x) and math.isfinite(message.twist.angular.z):
            self.cmd_pub.publish(message.twist)
            self.last_command = self.get_clock().now()

    def on_odom(self, message):
        pose = PoseStamped()
        pose.header = message.header
        pose.pose = message.pose.pose
        self.pose_pub.publish(pose)

    def check_timeout(self):
        if self.last_command is not None:
            elapsed = (self.get_clock().now() - self.last_command).nanoseconds
            if elapsed < 0 or elapsed >= 300_000_000:
                self.cmd_pub.publish(Twist())
                self.last_command = None


def main():
    rclpy.init()
    node = TrackingBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
