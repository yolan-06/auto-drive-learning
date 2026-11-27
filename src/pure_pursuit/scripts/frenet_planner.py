#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import csv
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import math
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
# 【修改】导入 can_msgs::ecu 消息类型
# 【新增】导入 vehicle_status 消息类型
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from std_srvs.srv import SetBool

CSV_COLUMNS = (
    "s_m", "lateral_error_m", "heading_error_rad", "velocity_error_ms", "x", "y"
)


class FrenetPlannerEnhanced(Node):
    def __init__(self):
        super().__init__('frenet_planner_enhanced_node', enable_rosout=False)
        default_path = Path(get_package_share_directory('pure_pursuit')) / 'paths' / 'global_path_with_velocity.csv'
        self.path_file = self.declare_parameter('path_file', str(default_path)).value
        self.pose_topic = self.declare_parameter('pose_topic', 'gnss_pose').value
        self.output_raw_csv_file = self.declare_parameter(
            'output_raw_csv_file', 'tracking_errors_raw.csv').value
        self.output_downsampled_csv_file = self.declare_parameter(
            'output_downsampled_csv_file', 'tracking_errors_downsampled_1m.csv').value
        self.output_graph_file = self.declare_parameter(
            'output_graph_file', 'tracking_errors.png').value
        self.downsample_interval = self.declare_parameter('downsample_interval', 1.0).value
        self.track_progress = self.declare_parameter('track_progress', False).value
        self.ref_path = self.load_path()

        self.ref_s, self.ref_yaw = self.calculate_path_properties()
        self.progress_s = 0.0

        # --- 状态变量 ---
        self.is_triggered = self.declare_parameter('record_on_start', False).value
        self.current_pose = None

        self.actual_velocity = None
        self.desired_velocity = None

        self.s_data, self.l_data, self.heading_error_data, self.velocity_error_data, self.x_data, self.y_data = [], [], [], [], [], []

        self.create_subscription(PoseStamped, self.pose_topic, self.pose_callback, qos_profile_sensor_data)
        if self.declare_parameter('use_ecu_feedback', False).value:
            from can_msgs.msg import Ecu, VehicleStatus
            status_topic = self.declare_parameter('vehicle_status_topic', '/vehicle_status').value
            ecu_topic = self.declare_parameter('ecu_topic', '/ecu').value
            self.create_subscription(VehicleStatus, status_topic, self.vehicle_status_callback, qos_profile_sensor_data)
            self.create_subscription(Ecu, ecu_topic, self.ecu_callback, qos_profile_sensor_data)
        else:
            odom_topic = self.declare_parameter('odom_topic', 'odom').value
            twist_topic = self.declare_parameter('twist_topic', 'twist_raw').value
            self.create_subscription(Odometry, odom_topic, self.odom_callback, qos_profile_sensor_data)
            self.create_subscription(TwistStamped, twist_topic, self.twist_callback, qos_profile_sensor_data)
        self.create_service(SetBool, '~/toggle_logging', self.handle_toggle_logging)

    def vehicle_status_callback(self, msg):
        self.actual_velocity = msg.cur_speed / 3.6

    def ecu_callback(self, msg):
        self.desired_velocity = msg.motor / 3.6

    def odom_callback(self, msg):
        self.actual_velocity = msg.twist.twist.linear.x

    def twist_callback(self, msg):
        self.desired_velocity = msg.twist.linear.x

    def handle_toggle_logging(self, request, response):
        if request.data and self.current_pose is None:
            response.success = False
            response.message = "Cannot start logging, no pose received yet."
            return response
        self.is_triggered = request.data
        response.success = True
        response.message = "Logging started." if request.data else "Logging stopped."
        return response

    def pose_callback(self, msg):
        self.current_pose = msg.pose
        if self.is_triggered and self.actual_velocity is not None and self.desired_velocity is not None:
            current_x, current_y = self.current_pose.position.x, self.current_pose.position.y
            orientation_q = self.current_pose.orientation
            current_yaw = math.atan2(
                2 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y),
                1 - 2 * (orientation_q.y**2 + orientation_q.z**2),
            )
            s, l, heading_error = self.cartesian_to_frenet(current_x, current_y, current_yaw)
            # 此处的 self.actual_velocity 和 self.desired_velocity 都已经转换为 m/s
            velocity_error = self.desired_velocity - self.actual_velocity
            self.s_data.append(s); self.l_data.append(l); self.heading_error_data.append(heading_error)
            self.velocity_error_data.append(velocity_error); self.x_data.append(current_x); self.y_data.append(current_y)
    
    def find_closest_waypoint(self, current_x, current_y):
        """在整个参考路径上找到离当前位置最近的点的索引"""
        distances = np.linalg.norm(self.ref_path - np.array([current_x, current_y]), axis=1)
        closest_index = np.argmin(distances)
        return closest_index

    def cartesian_to_frenet(self, current_x, current_y, current_yaw):
        if self.track_progress:
            return self.project_near_progress(current_x, current_y, current_yaw)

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

        length_squared = path_dx**2 + path_dy**2
        proj_val = (vec_x * path_dx + vec_y * path_dy) / length_squared if length_squared else 0.0
        proj_val = max(0.0, min(1.0, proj_val))

        s = self.ref_s[prev_idx] + proj_val * math.sqrt(path_dx**2 + path_dy**2)
        cross_product = path_dx * vec_y - path_dy * vec_x
        proj_point_x = ref_x1 + proj_val * path_dx
        proj_point_y = ref_y1 + proj_val * path_dy
        l = np.sign(cross_product) * math.sqrt((current_x - proj_point_x)**2 + (current_y - proj_point_y)**2)
        path_yaw = self.ref_yaw[closest_idx]
        heading_error = self.normalize_angle(current_yaw - path_yaw)
        return s, l, heading_error

    def project_near_progress(self, current_x, current_y, current_yaw):
        # Simulations spawn at the first waypoint. Keep the search local so
        # another lap or a nearby return leg cannot steal the current match.
        first = max(0, np.searchsorted(self.ref_s, self.progress_s - 1.0) - 1)
        last = min(len(self.ref_path) - 1, np.searchsorted(self.ref_s, self.progress_s + 2.0))
        starts = self.ref_path[first:last]
        segments = self.ref_path[first + 1:last + 1] - starts
        offsets = np.array([current_x, current_y]) - starts
        squared_length = np.einsum('ij,ij->i', segments, segments)
        dot = np.einsum('ij,ij->i', offsets, segments)
        fraction = np.divide(dot, squared_length, out=np.zeros_like(dot), where=squared_length > 0)
        np.clip(fraction, 0.0, 1.0, out=fraction)
        residuals = offsets - fraction[:, None] * segments
        index = np.argmin(np.einsum('ij,ij->i', residuals, residuals))
        segment_length = math.sqrt(squared_length[index])
        s = self.ref_s[first + index] + fraction[index] * segment_length
        self.progress_s = max(self.progress_s, s)
        dx, dy = segments[index]
        x, y = offsets[index]
        lateral = (dx * y - dy * x) / segment_length if segment_length else 0.0
        heading = self.normalize_angle(current_yaw - self.ref_yaw[first + index])
        return s, lateral, heading

    def save_csv(self, filename, rows):
        path = Path(filename)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('w', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(CSV_COLUMNS)
            writer.writerows(rows)
        self.get_logger().info(f"Tracking errors saved to {path}")

    def downsample_rows(self, rows):
        last_s = -math.inf
        for row in rows:
            if row[0] - last_s >= self.downsample_interval:
                yield row
                last_s = row[0]

    def generate_error_graphs(self):
        self.get_logger().info("Generating tracking error graphs")
        try:
            Path(self.output_graph_file).parent.mkdir(parents=True, exist_ok=True)
            if self.track_progress:
                fig, (route, *axs) = plt.subplots(4, 1, figsize=(10, 20))
                route.plot(*self.ref_path.T, color='0.6', label='Reference')
                route.plot(self.x_data, self.y_data, label='Measured')
                route.set(xlabel='X (m)', ylabel='Y (m)', title='Reference and measured trajectory')
                route.set_aspect('equal', adjustable='datalim')
                route.legend()
                route.grid(True)
            else:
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
            plt.close(fig)
            self.get_logger().info(f"Tracking error graphs saved to {self.output_graph_file}")
        except Exception as e:
            self.get_logger().error(f"Error generating graphs: {e}")
            
    def save_outputs(self):
        if not self.s_data:
            return
        rows = list(zip(
            self.s_data, self.l_data, self.heading_error_data,
            self.velocity_error_data, self.x_data, self.y_data,
        ))
        self.save_csv(self.output_raw_csv_file, rows)
        self.save_csv(self.output_downsampled_csv_file, self.downsample_rows(rows))
        self.generate_error_graphs()

    def load_path(self):
        with open(self.path_file, newline='') as source:
            path = [(float(row['x']), float(row['y'])) for row in csv.DictReader(source)]
        if len(path) < 2:
            raise ValueError(f"Expected at least two waypoints in {self.path_file}")
        path = np.array(path)
        if self.track_progress:
            keep = np.r_[True, np.any(np.diff(path, axis=0) != 0.0, axis=1)]
            path = path[keep]
            if len(path) < 2 or not np.isfinite(path).all():
                raise ValueError(f"Expected a finite trajectory with two distinct waypoints in {self.path_file}")
        return path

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
                node.save_outputs()
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
