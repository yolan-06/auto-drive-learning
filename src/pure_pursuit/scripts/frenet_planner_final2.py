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
from geometry_msgs.msg import PoseStamped, Twist
# 【修改】移除了不再需要的 Odometry 消息类型
# from nav_msgs.msg import Odometry
# 【新增】导入 can_msgs::vehicle_status 对应的消息类型
from can_msgs.msg import VehicleStatus
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import os
from std_srvs.srv import SetBool

class FrenetPlannerEnhanced(Node):
    def __init__(self):
        super().__init__('frenet_planner_enhanced_node', enable_rosout=False)

        # --- 参数 ---
        self.path_file = self.declare_parameter('path_file', str(Path(get_package_share_directory('pure_pursuit')) / 'paths' / 'global_path_with_velocity.csv')).value
        self.pose_topic = self.declare_parameter('pose_topic', '/gnss_pose').value
        # 【修改】定义新的 vehicle_status 话题参数
        self.vehicle_status_topic = self.declare_parameter('vehicle_status_topic', '/vehicle_status').value
        self.cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        
        self.output_raw_csv_file = self.declare_parameter('output_raw_csv_file', 'tracking_errors_raw.csv').value
        self.output_downsampled_csv_file = self.declare_parameter('output_downsampled_csv_file', 'tracking_errors_downsampled_1m.csv').value
        self.downsample_interval = self.declare_parameter('downsample_interval', 1.0).value
        
        self.output_graph_file = self.declare_parameter('output_graph_file', 'tracking_errors.png').value

        self.ref_path = self.load_path()
        if self.ref_path is None:
            raise ValueError(f"Failed to load path file {self.path_file}")

        self.ref_s, self.ref_yaw = self.calculate_path_properties()

        # --- 状态变量 ---
        self.is_triggered = False
        self.current_pose = None

        self.actual_velocity = 0.0
        self.desired_velocity = 0.0

        self.s_data, self.l_data, self.heading_error_data, self.velocity_error_data, self.x_data, self.y_data = [], [], [], [], [], []

        # --- 订阅者 和 服务 ---
        self.pose_sub = self.create_subscription(PoseStamped, self.pose_topic, self.pose_callback, qos_profile_sensor_data)
        # 【修改】将 /odom 订阅者替换为 /vehicle_status 订阅者
        self.status_sub = self.create_subscription(VehicleStatus, self.vehicle_status_topic, self.vehicle_status_callback, qos_profile_sensor_data)
        self.cmd_vel_sub = self.create_subscription(Twist, self.cmd_vel_topic, self.cmd_vel_callback, qos_profile_sensor_data)
        self.trigger_service = self.create_service(SetBool, '~/toggle_logging', self.handle_toggle_logging)
        self.get_logger().info("Service '~toggle_logging' is ready.")

        self.get_logger().info("Frenet Planner Enhanced Node is running.")

    # 【新增】用于处理 /vehicle_status 消息的回调函数
    def vehicle_status_callback(self, msg):
        # 从 cur_speed 字段获取速度值(km/h) 
        # 将其除以 3.6 转换为 m/s，并赋给 actual_velocity
        self.actual_velocity = msg.cur_speed / 3.6
        
    def ensure_dir_exists(self, filepath):
        directory = os.path.dirname(filepath)
        if not os.path.exists(directory):
            try:
                os.makedirs(directory)
                self.get_logger().info("Created directory: %s" % (directory,))
            except OSError as e:
                self.get_logger().error("Failed to create directory %s: %s" % (directory, e,))
                
    def handle_toggle_logging(self, req, _response):
        if req.data:
            if self.is_triggered: return SetBool.Response(success=True, message="Logging is already active.")
            if self.current_pose is None: return SetBool.Response(success=False, message="Cannot start logging, no pose received yet.")
            self.is_triggered = True
            self.get_logger().info("Logging started by manual trigger.")
            return SetBool.Response(success=True, message="Logging started.")
        else:
            if not self.is_triggered: return SetBool.Response(success=True, message="Logging is already stopped.")
            self.is_triggered = False
            self.get_logger().info("Logging stopped by manual trigger.")
            return SetBool.Response(success=True, message="Logging stopped.")

    def pose_callback(self, msg):
        self.current_pose = msg.pose
        if self.is_triggered:
            current_x, current_y = self.current_pose.position.x, self.current_pose.position.y
            orientation_q = self.current_pose.orientation
            current_yaw = math.atan2(2 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y),
                                     1 - 2 * (orientation_q.y**2 + orientation_q.z**2))
            s, l, heading_error = self.cartesian_to_frenet(current_x, current_y, current_yaw)
            # 此处的 self.actual_velocity 现在由 vehicle_status_callback 更新
            velocity_error = self.desired_velocity - self.actual_velocity
            self.s_data.append(s); self.l_data.append(l); self.heading_error_data.append(heading_error)
            self.velocity_error_data.append(velocity_error); self.x_data.append(current_x); self.y_data.append(current_y)
            self.get_logger().info("s: %.2f, l: %.2f, h_err: %.2f rad, v_err: %.2f m/s" % (s, l, heading_error, velocity_error,), throttle_duration_sec=1.0)
    
    def find_closest_waypoint(self, current_x, current_y):
        """在整个参考路径上找到离当前位置最近的点的索引"""
        distances = np.linalg.norm(self.ref_path - np.array([current_x, current_y]), axis=1)
        closest_index = np.argmin(distances)
        return closest_index

    def cartesian_to_frenet(self, current_x, current_y, current_yaw):
        closest_idx = self.find_closest_waypoint(current_x, current_y)

        if closest_idx >= len(self.ref_path) - 1:
            prev_idx = len(self.ref_path) - 2
        else:
            prev_idx = closest_idx
        next_idx = prev_idx + 1

        ref_x1, ref_y1 = self.ref_path[prev_idx]
        ref_x2, ref_y2 = self.ref_path[next_idx]
        path_dx, path_dy = ref_x2 - ref_x1, ref_y2 - ref_y1
        vec_x, vec_y = current_x - ref_x1, current_y - ref_y1

        proj_val = (vec_x * path_dx + vec_y * path_dy) / (path_dx**2 + path_dy**2)
        proj_val = max(0.0, min(1.0, proj_val))

        s = self.ref_s[prev_idx] + proj_val * math.sqrt(path_dx**2 + path_dy**2)
        cross_product = path_dx * vec_y - path_dy * vec_x
        proj_point_x = ref_x1 + proj_val * path_dx
        proj_point_y = ref_y1 + proj_val * path_dy
        l = np.sign(cross_product) * math.sqrt((current_x - proj_point_x)**2 + (current_y - proj_point_y)**2)
        path_yaw = self.ref_yaw[closest_idx]
        heading_error = self.normalize_angle(current_yaw - path_yaw)
        return s, l, heading_error

    # ... 其他所有函数 (save_raw_csv, save_downsampled_csv, etc.) 保持不变 ...
    def save_raw_csv(self):
        self.get_logger().info("Attempting to save raw tracking error data to CSV...")
        try:
            self.ensure_dir_exists(self.output_raw_csv_file)
            if os.path.exists(self.output_raw_csv_file): os.remove(self.output_raw_csv_file)
            min_len = min(len(self.s_data), len(self.l_data), len(self.heading_error_data), 
                          len(self.velocity_error_data), len(self.x_data), len(self.y_data))
            error_data_dict = {
                's_m': self.s_data[:min_len], 'lateral_error_m': self.l_data[:min_len],
                'heading_error_rad': self.heading_error_data[:min_len], 'velocity_error_ms': self.velocity_error_data[:min_len],
                'x': self.x_data[:min_len], 'y': self.y_data[:min_len]
            }
            with open(self.output_raw_csv_file, 'w', newline='') as output:
                writer = csv.writer(output)
                writer.writerow(error_data_dict)
                writer.writerows(zip(*error_data_dict.values()))
            self.get_logger().info("Raw tracking error data saved successfully to %s" % (self.output_raw_csv_file,))
        except Exception as e:
            self.get_logger().error("Error saving raw data to CSV: %s" % (e,))
            
    def save_downsampled_csv(self):
        self.get_logger().info("Attempting to save downsampled tracking error data...")
        if not self.s_data: return
        try:
            self.ensure_dir_exists(self.output_downsampled_csv_file)
            if os.path.exists(self.output_downsampled_csv_file): os.remove(self.output_downsampled_csv_file)
            downsampled_data = { 's_m': [], 'lateral_error_m': [], 'heading_error_rad': [], 'velocity_error_ms': [], 'x': [], 'y': [] }
            last_s_saved = -float('inf')
            for i in range(len(self.s_data)):
                if self.s_data[i] - last_s_saved >= self.downsample_interval:
                    downsampled_data['s_m'].append(self.s_data[i])
                    downsampled_data['lateral_error_m'].append(self.l_data[i])
                    downsampled_data['heading_error_rad'].append(self.heading_error_data[i])
                    downsampled_data['velocity_error_ms'].append(self.velocity_error_data[i])
                    downsampled_data['x'].append(self.x_data[i])
                    downsampled_data['y'].append(self.y_data[i])
                    last_s_saved = self.s_data[i]
            with open(self.output_downsampled_csv_file, 'w', newline='') as output:
                writer = csv.writer(output)
                writer.writerow(downsampled_data)
                writer.writerows(zip(*downsampled_data.values()))
            self.get_logger().info("Downsampled tracking error data saved successfully to %s" % (self.output_downsampled_csv_file,))
        except Exception as e:
            self.get_logger().error("Error saving downsampled data to CSV: %s" % (e,))
            
    def generate_error_graphs(self):
        self.get_logger().info("Attempting to generate tracking error graphs...")
        try:
            self.ensure_dir_exists(self.output_graph_file)
            if os.path.exists(self.output_graph_file): os.remove(self.output_graph_file)
            fig, axs = plt.subplots(3, 1, figsize=(10, 18))
            fig.suptitle('Vehicle Tracking Errors', fontsize=16)
            axs[0].plot(self.s_data, self.l_data, marker='.', linestyle='-', markersize=2)
            axs[0].set_xlabel('S (m)'); axs[0].set_ylabel('Lateral Error (m)'); axs[0].set_title('Lateral Error vs. S'); axs[0].grid(True)
            axs[1].plot(self.s_data, np.degrees(self.heading_error_data), marker='.', linestyle='-', markersize=2, color='g')
            axs[1].set_xlabel('S (m)'); axs[1].set_ylabel('Heading Error (degrees)'); axs[1].set_title('Heading Error vs. S'); axs[1].grid(True)
            axs[2].plot(self.s_data, self.velocity_error_data, marker='.', linestyle='-', markersize=2, color='r')
            axs[2].set_xlabel('S (m)'); axs[2].set_ylabel('Velocity Error (m/s)'); axs[2].set_title('Velocity Error vs. S'); axs[2].grid(True)
            plt.tight_layout(rect=[0, 0.03, 1, 0.95])
            plt.savefig(self.output_graph_file)
            self.get_logger().info("Tracking error graphs saved to %s" % (self.output_graph_file,))
        except Exception as e:
            self.get_logger().error("Error generating graphs: %s" % (e,))
            
    def shutdown_hook(self):
        self.get_logger().info("Shutting down Frenet Planner Enhanced Node. Saving data...")
        if not self.s_data:
            self.get_logger().info("No data collected. Nothing to save.")
            return
        self.save_raw_csv()
        self.save_downsampled_csv()
        self.generate_error_graphs()
        
    def load_path(self):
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
            
    def calculate_path_properties(self):
        s_coords = [0.0]
        yaws = []
        for i in range(len(self.ref_path) - 1):
            dx = self.ref_path[i+1, 0] - self.ref_path[i, 0]
            dy = self.ref_path[i+1, 1] - self.ref_path[i, 1]
            dist = math.sqrt(dx**2 + dy**2)
            s_coords.append(s_coords[-1] + dist)
            yaws.append(math.atan2(dy, dx))
        yaws.append(yaws[-1])
        return np.array(s_coords), np.array(yaws)
        
    def normalize_angle(self, angle):
        while angle > math.pi: angle -= 2 * math.pi
        while angle < -math.pi: angle += 2 * math.pi
        return angle
        
    # 【修改】删除了旧的 odom_callback 函数
    # def odom_callback(self, msg):
    #     self.actual_velocity = msg.twist.twist.linear.x

    def cmd_vel_callback(self, msg):
        self.desired_velocity = msg.linear.x

if __name__ == '__main__':
    rclpy.init()
    node = None
    try:
        node = FrenetPlannerEnhanced()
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
