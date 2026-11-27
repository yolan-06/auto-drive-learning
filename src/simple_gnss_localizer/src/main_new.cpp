#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <iostream>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <cmath>

#include "gnss_localizer/utils.h"

const double PI = M_PI;

static rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher;
static std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster;
static rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stat_publisher;
static rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher;
static rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher;
static std_msgs::msg::Bool gnss_stat_msg;

static geometry_msgs::msg::PoseStamped _prev_pose;
static geometry_msgs::msg::Quaternion _quat;
nav_msgs::msg::Path nav_path_;

static double yaw;
static bool _orientation_ready = false;

Eigen::Vector3d init_lla_;
static bool _first_fix_gnss = false;

bool _save_origin = false;
bool _load_origin = false;
double ori_lat, ori_lon, ori_alt;

static void syncCallback(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& gnss_msg,
                        const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg)
{
    // 调试日志：确认接收到数据和时间戳
    double time_diff = fabs(rclcpp::Time(gnss_msg->header.stamp).seconds() - rclcpp::Time(imu_msg->header.stamp).seconds());
    RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "SyncCallback: GNSS [lat=%.8f, lon=%.8f, alt=%.8f, status=%d, stamp=%f], "
             "IMU [x=%.3f, y=%.3f, z=%.3f, w=%.3f, stamp=%f], time_diff=%f",
             gnss_msg->latitude, gnss_msg->longitude, gnss_msg->altitude, gnss_msg->status.status, rclcpp::Time(gnss_msg->header.stamp).seconds(),
             imu_msg->orientation.x, imu_msg->orientation.y, imu_msg->orientation.z, imu_msg->orientation.w, rclcpp::Time(imu_msg->header.stamp).seconds(),
             time_diff);

    // 检查 IMU 四元数有效性（放宽容差）
    double norm = sqrt(imu_msg->orientation.x * imu_msg->orientation.x +
                       imu_msg->orientation.y * imu_msg->orientation.y +
                       imu_msg->orientation.z * imu_msg->orientation.z +
                       imu_msg->orientation.w * imu_msg->orientation.w);
    if (fabs(norm - 1.0) > 0.1)
    {
        RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "Invalid IMU quaternion, norm=%f, skipping", norm);
        return;
    }

    // 处理 IMU 数据
    tf2::Quaternion q(imu_msg->orientation.x, imu_msg->orientation.y,
                     imu_msg->orientation.z, imu_msg->orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, yaw);
    if (yaw < -PI) yaw += 2 * PI;
    else if (yaw > PI) yaw -= 2 * PI;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, yaw);
    _quat = tf2::toMsg(orientation);
    _orientation_ready = true;
    RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "IMU yaw: %.3f, orientation_ready: %d", yaw, _orientation_ready);

    // 检查 GNSS 数据状态
    if (gnss_msg->status.status != 0 && gnss_msg->status.status != 2)
    {
        RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "[GpsCallBack]: Bad gps message, status=%d", gnss_msg->status.status);
    }

    if (!_first_fix_gnss)
    {
        init_lla_ = Eigen::Vector3d(gnss_msg->latitude, gnss_msg->longitude, gnss_msg->altitude);
        _first_fix_gnss = true;
        if (_save_origin)
        {
            RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "ori gnss: %.8f,%.8f,%.8f", init_lla_[0], init_lla_[1], init_lla_[2]);
        }
        RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "first gnss: %.8f,%.8f,%.8f", init_lla_[0], init_lla_[1], init_lla_[2]);
    }
    if (_load_origin)
    {
        init_lla_ = Eigen::Vector3d(ori_lat, ori_lon, ori_alt);
        RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "Loaded origin: %.8f,%.8f,%.8f", ori_lat, ori_lon, ori_alt);
    }

    Eigen::Vector3d enu;
    ImuGpsLocalization::ConvertLLAToENU(init_lla_, 
        Eigen::Vector3d(gnss_msg->latitude, gnss_msg->longitude, gnss_msg->altitude), &enu);
    RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "ENU: x=%.3f, y=%.3f, z=%.3f", enu(0), enu(1), enu(2));

    geometry_msgs::msg::PoseStamped pose;
    pose.header = gnss_msg->header;
    pose.header.frame_id = "map";
    pose.pose.position.x = enu(0);
    pose.pose.position.y = enu(1);
    pose.pose.position.z = enu(2);

    // 放宽 ENU 坐标检查，仅检查 x 和 y
    if (pose.pose.position.x == 0.0 && pose.pose.position.y == 0.0)
    {
        gnss_stat_msg.data = false;
        RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "Invalid ENU coordinates, setting gnss_stat to false");
    }
    else
    {
        gnss_stat_msg.data = true;
    }

    // 计算与前一位置的距离
    double distance = sqrt(pow(pose.pose.position.y - _prev_pose.pose.position.y, 2) +
                          pow(pose.pose.position.x - _prev_pose.pose.position.x, 2));
    RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "Distance to previous pose: %.3f", distance);

    if (_orientation_ready)
    {
        pose.pose.orientation = _quat;

        nav_msgs::msg::Odometry odometry_pose;
        odometry_pose.header = pose.header;
        odometry_pose.pose.pose = pose.pose;
        odometry_pose.pose.covariance[0] = 0.01;
        odometry_pose.pose.covariance[7] = 0.01;
        odometry_pose.pose.covariance[14] = 0.01;

        RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "Publishing pose: x=%.3f, y=%.3f, z=%.3f, yaw=%.3f",
                 pose.pose.position.x, pose.pose.position.y, pose.pose.position.z, yaw);
        pose_publisher->publish(pose);
        odometry_publisher->publish(odometry_pose);
        stat_publisher->publish(gnss_stat_msg);

        nav_path_.header = pose.header;
        nav_path_.poses.push_back(pose);
        path_publisher->publish(nav_path_);

        tf2::Transform transform;
        tf2::Quaternion q;
        transform.setOrigin(tf2::Vector3(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z));
        q.setRPY(0, 0, yaw);
        transform.setRotation(q);

        geometry_msgs::msg::TransformStamped tf_message;
        tf_message.header.stamp = gnss_msg->header.stamp;
        tf_message.header.frame_id = "map";
        tf_message.child_frame_id = "gps";
        tf_message.transform = tf2::toMsg(transform);
        broadcaster->sendTransform(tf_message);

        _prev_pose = pose;
    }
    else
    {
        RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "Orientation not ready, skipping publish");
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("gnss_localizer");
  broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);

    _save_origin = node->declare_parameter("save_origin", _save_origin);
    _load_origin = node->declare_parameter("load_origin", _load_origin);
    ori_lat = node->declare_parameter("ori_lat", ori_lat);
    ori_lon = node->declare_parameter("ori_lon", ori_lon);
    ori_alt = node->declare_parameter("ori_alt", ori_alt);

    std::string gnss_topic, imu_topic;
    gnss_topic = node->declare_parameter<std::string>("gnss_topic", "/gps/fix");
    imu_topic = node->declare_parameter<std::string>("imu_topic", "/imu");

    RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "Parameters: save_origin=%d, load_origin=%d, ori_lat=%.8f, ori_lon=%.8f, ori_alt=%.8f",
             _save_origin, _load_origin, ori_lat, ori_lon, ori_alt);
    RCLCPP_INFO(rclcpp::get_logger("gnss_localizer"), "Subscribing to GNSS topic: %s, IMU topic: %s", gnss_topic.c_str(), imu_topic.c_str());

    pose_publisher = node->create_publisher<geometry_msgs::msg::PoseStamped>("gnss_pose", 1000);
    stat_publisher = node->create_publisher<std_msgs::msg::Bool>("/gnss_stat", 1000);
    path_publisher = node->create_publisher<nav_msgs::msg::Path>("nav_path", 10);
    odometry_publisher = node->create_publisher<nav_msgs::msg::Odometry>("gnss_odometry", 1000);

    message_filters::Subscriber<sensor_msgs::msg::NavSatFix> gnss_sub(node, gnss_topic, rmw_qos_profile_sensor_data);
    message_filters::Subscriber<sensor_msgs::msg::Imu> imu_sub(node, imu_topic, rmw_qos_profile_sensor_data);
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::NavSatFix, sensor_msgs::msg::Imu> MySyncPolicy;
    message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(1000), gnss_sub, imu_sub);
    sync.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.02)); // 20ms 容差
    sync.registerCallback(&syncCallback);

    rclcpp::spin(node);
  pose_publisher.reset();
  broadcaster.reset();
  stat_publisher.reset();
  path_publisher.reset();
  odometry_publisher.reset();
  rclcpp::shutdown();
    return 0;
}