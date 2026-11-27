#!/usr/bin/env python3
"""ROS 2 planar vehicle for running the path trackers without a simulator server."""

import csv
import math
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class KinematicVehicle(Node):
    def __init__(self):
        super().__init__('kinematic_vehicle')
        default_path = Path(get_package_share_directory('pure_pursuit')) / 'paths' / 'simulation_path.csv'
        path = self.declare_parameter('waypoints_file', str(default_path)).value
        offset = self.declare_parameter('start_lateral_offset', 0.35).value
        if not math.isfinite(offset):
            raise ValueError('start_lateral_offset must be finite')

        with open(path, newline='') as source:
            first = next(csv.DictReader(source), None)
        if first is None:
            raise ValueError(f'No starting waypoint in {path}')
        x, y, self.z, self.yaw = (float(first[key]) for key in ('x', 'y', 'z', 'yaw'))
        if not all(map(math.isfinite, (x, y, self.z, self.yaw))):
            raise ValueError(f'Starting waypoint must be finite in {path}')
        self.x = x - offset * math.sin(self.yaw)
        self.y = y + offset * math.cos(self.yaw)

        self.pose_pub = self.create_publisher(PoseStamped, 'gnss_pose', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, 'odom', qos_profile_sensor_data)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(TwistStamped, 'twist_raw', self.on_command, qos_profile_sensor_data)

        self.period = 0.02
        self.command_timeout = 0.25
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_update = self.steady_clock.now().nanoseconds
        self.last_command = None
        self.speed = self.yaw_rate = 0.0
        self.create_timer(self.period, self.step, clock=self.steady_clock)

    def on_command(self, message):
        speed, yaw_rate = message.twist.linear.x, message.twist.angular.z
        if math.isfinite(speed) and math.isfinite(yaw_rate):
            self.speed, self.yaw_rate = speed, yaw_rate
            self.last_command = self.steady_clock.now().nanoseconds

    def step(self):
        now = self.steady_clock.now().nanoseconds
        dt = min((now - self.last_update) * 1e-9, 2.0 * self.period)
        self.last_update = now
        if self.last_command is None or (now - self.last_command) * 1e-9 > self.command_timeout:
            self.speed = self.yaw_rate = 0.0

        # Integrate a constant planar twist over this step, including the straight-line limit.
        half_turn = self.yaw_rate * dt / 2.0
        distance = self.speed * dt
        if abs(half_turn) > 1e-8:
            distance *= math.sin(half_turn) / half_turn
        self.x += distance * math.cos(self.yaw + half_turn)
        self.y += distance * math.sin(self.yaw + half_turn)
        self.yaw = math.remainder(self.yaw + 2.0 * half_turn, math.tau)

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.x, self.y, self.z
        pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        odom = Odometry()
        odom.header = pose.header
        odom.child_frame_id = 'base_link'
        odom.pose.pose = pose.pose
        odom.twist.twist.linear.x = self.speed
        odom.twist.twist.angular.z = self.yaw_rate
        self.odom_pub.publish(odom)
        self.pose_pub.publish(pose)

        transform = TransformStamped()
        transform.header = pose.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = self.z
        transform.transform.rotation = pose.pose.orientation
        self.tf.sendTransform(transform)


def main():
    rclpy.init()
    node = None
    try:
        node = KinematicVehicle()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
