#!/usr/bin/env python3

import csv
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import math
from geometry_msgs.msg import PoseStamped
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import os # 导入os库

class FrenetPlanner(Node):
    def __init__(self):
        # 初始化ROS节点
        super().__init__('frenet_planner_node', enable_rosout=False)

        # --- 从参数服务器获取参数 ---
        self.path_file = self.declare_parameter('path_file', str(Path(get_package_share_directory('pure_pursuit')) / 'paths' / 'global_path36412.csv')).value
        self.pose_topic = self.declare_parameter('pose_topic', '/gnss_pose').value
        self.trigger_distance = self.declare_parameter('trigger_distance', 5.0).value
        # 这两个变量会从您的 frent_test.launch 文件中获取文件名
        self.output_sl_file = self.declare_parameter('output_sl_file', 'sl_data.csv').value
        self.output_graph_file = self.declare_parameter('output_graph_file', 'sl_graph.png').value

        # 读取参考路径
        self.ref_path = self.load_path()
        if self.ref_path is None:
            raise ValueError(f"Failed to load path file {self.path_file}")

        # 预计算路径的累积距离（s坐标）
        self.ref_s = self.calculate_s_coordinates()

        # 状态变量
        self.is_triggered = False
        self.s_data = []
        self.l_data = []

        # 订阅车辆位姿话题
        self.pose_sub = self.create_subscription(PoseStamped, self.pose_topic, self.pose_callback, qos_profile_sensor_data)

        # 设置ROS关闭时的统一回调函数

        self.get_logger().info("Frenet Planner Node is running. Waiting for pose messages...")

    def load_path(self):
        """从CSV文件加载路径点"""
        try:
            with open(self.path_file, newline='') as source:
                path = np.array([(float(row['x']), float(row['y'])) for row in csv.DictReader(source)])
            if len(path) < 2:
                raise ValueError('Expected at least two waypoints')
            self.get_logger().info("Path loaded successfully with %d waypoints." % (len(path),))
            return path
        except Exception as e:
            self.get_logger().error("Error loading path file: %s" % (e,))
            return None

    def calculate_s_coordinates(self):
        """预计算参考路径上每个点的s坐标（累积距离）"""
        s_coords = [0.0]
        for i in range(1, len(self.ref_path)):
            dx = self.ref_path[i, 0] - self.ref_path[i-1, 0]
            dy = self.ref_path[i, 1] - self.ref_path[i-1, 1]
            dist = math.sqrt(dx**2 + dy**2)
            s_coords.append(s_coords[-1] + dist)
        return np.array(s_coords)

    def find_closest_waypoint(self, current_x, current_y):
        """在参考路径上找到离当前位置最近的点的索引"""
        distances = np.linalg.norm(self.ref_path - np.array([current_x, current_y]), axis=1)
        closest_index = np.argmin(distances)
        return closest_index

    def cartesian_to_frenet(self, current_x, current_y, current_yaw):
        """将笛卡尔坐标转换为Frenet坐标"""
        closest_idx = self.find_closest_waypoint(current_x, current_y)

        if closest_idx >= len(self.ref_path) - 1:
            prev_idx = len(self.ref_path) - 2
        else:
            prev_idx = closest_idx
        
        next_idx = prev_idx + 1

        ref_x1, ref_y1 = self.ref_path[prev_idx]
        ref_x2, ref_y2 = self.ref_path[next_idx]
        
        path_dx = ref_x2 - ref_x1
        path_dy = ref_y2 - ref_y1
        
        vec_x = current_x - ref_x1
        vec_y = current_y - ref_y1

        proj_val = (vec_x * path_dx + vec_y * path_dy) / (path_dx**2 + path_dy**2)
        proj_val = max(0.0, min(1.0, proj_val))

        s = self.ref_s[prev_idx] + proj_val * math.sqrt(path_dx**2 + path_dy**2)

        cross_product = path_dx * vec_y - path_dy * vec_x
        proj_point_x = ref_x1 + proj_val * path_dx
        proj_point_y = ref_y1 + proj_val * path_dy
        
        l = np.sign(cross_product) * math.sqrt((current_x - proj_point_x)**2 + (current_y - proj_point_y)**2)
                                               
        return s, l

    def pose_callback(self, msg):
        """处理接收到的位姿消息"""
        current_x = msg.pose.position.x
        current_y = msg.pose.position.y
        
        if not self.is_triggered:
            first_point = self.ref_path[0]
            distance_to_start = math.sqrt((current_x - first_point[0])**2 + (current_y - first_point[1])**2)
            if distance_to_start < self.trigger_distance:
                self.is_triggered = True
                self.get_logger().info("Vehicle has approached the starting point. Starting SL data collection.")
        
        if self.is_triggered:
            orientation_q = msg.pose.orientation
            current_yaw = math.atan2(2 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y),
                                     1 - 2 * (orientation_q.y**2 + orientation_q.z**2))
            s, l = self.cartesian_to_frenet(current_x, current_y, current_yaw)
            self.s_data.append(s)
            self.l_data.append(l)
            self.get_logger().info("Current Frenet coordinates: s=%.2f, l=%.2f" % (s, l,), throttle_duration_sec=1.0)

    def save_sl_to_csv(self):
        """将收集到的s和l数据保存到CSV文件"""
        self.get_logger().info("Attempting to save S-L data to CSV...")
        try:
            # 【核心修正】使用从launch文件读取的变量来检查和删除文件
            if os.path.exists(self.output_sl_file):
                os.remove(self.output_sl_file)
                self.get_logger().info("Removed existing file: %s" % (self.output_sl_file,))
            
            sl_data_dict = {'s': self.s_data, 'l': self.l_data}
            with open(self.output_sl_file, 'w', newline='') as output:
                writer = csv.writer(output)
                writer.writerow(sl_data_dict)
                writer.writerows(zip(*sl_data_dict.values()))
            self.get_logger().info("S-L data saved successfully to %s" % (self.output_sl_file,))
        except Exception as e:
            self.get_logger().error("Error saving S-L data to CSV: %s" % (e,))

    def generate_sl_graph(self):
        """生成并保存S-L图"""
        self.get_logger().info("Attempting to generate S-L graph...")
        try:
            # 【核心修正】使用从launch文件读取的变量来检查和删除文件
            if os.path.exists(self.output_graph_file):
                os.remove(self.output_graph_file)
                self.get_logger().info("Removed existing file: %s" % (self.output_graph_file,))
            
            plt.figure(figsize=(10, 6))
            plt.plot(self.s_data, self.l_data, marker='.', linestyle='-', markersize=2)
            plt.xlabel('S (m)')
            plt.ylabel('L (m)')
            plt.title('S-L Graph of Vehicle Trajectory')
            plt.grid(True)
            plt.savefig(self.output_graph_file)
            self.get_logger().info("S-L graph saved to %s" % (self.output_graph_file,))
        except Exception as e:
            self.get_logger().error("Error generating S-L graph: %s" % (e,))

    def shutdown_hook(self):
        """节点关闭时执行的操作，统一处理数据保存"""
        self.get_logger().info("Shutting down Frenet Planner Node. Saving data...")
        if not self.s_data or not self.l_data:
            self.get_logger().info("No data collected. Nothing to save.")
            return
        
        self.save_sl_to_csv()
        self.generate_sl_graph()

if __name__ == '__main__':
    rclpy.init()
    node = None
    try:
        node = FrenetPlanner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.shutdown_hook()
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
