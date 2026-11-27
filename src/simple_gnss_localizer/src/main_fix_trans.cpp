
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <iostream>
#include <Eigen/Core>

#include "gnss_localizer/utils.h"
#include <Eigen/Geometry>
#include <Eigen/Dense>

static rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher;
static std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster;

static rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stat_publisher;
static rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher;
static rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher;
static std_msgs::msg::Bool gnss_stat_msg;

static geometry_msgs::msg::PoseStamped _prev_pose;
static geometry_msgs::msg::Quaternion _quat;
static geometry_msgs::msg::Quaternion _quat_old;
static float dx, dy;
nav_msgs::msg::Path nav_path_;

static double yaw;
static double yaw_old;
// true if position history is long enough to compute orientation
static bool _orientation_ready = false;
static bool _orientation_old_ready = false;
static bool initialize_ready = false;

Eigen::Vector3d init_lla_; // The initial reference gps point.
static bool _first_fix_gnss = false;


bool _save_origin = false;
bool _load_origin = false;
double ori_lat, ori_lon, ori_alt;

static void GNSSCallback(const sensor_msgs::msg::NavSatFix::ConstSharedPtr &msg)
{
  // Check the gps_status.
  if (msg->status.status == 2 || msg->status.status == 0)
  {
  }
  else
  {
    RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "[GpsCallBack]: Bad gps message!");
    // return;
  }

  if (!_first_fix_gnss)
  {
    init_lla_ = Eigen::Vector3d(msg->latitude,
                                msg->longitude,
                                msg->altitude);
    _first_fix_gnss = true;
    if (_save_origin)
    {
      //  TODO: save origin
      RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "ori gnss: %.8f,%.8f,%.8f", init_lla_[0], init_lla_[1], init_lla_[2]);
    }
    RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "first gnss: %.8f,%.8f,%.8f", init_lla_[0], init_lla_[1], init_lla_[2]);
  }
  if (_load_origin)
  {
    init_lla_ = Eigen::Vector3d(ori_lat, ori_lon, ori_alt);
  }

  tf2::Transform pose_transform;
  tf2::Quaternion pose_q;

  Eigen::Vector3d enu;
  ImuGpsLocalization::ConvertLLAToENU(init_lla_, Eigen::Vector3d(msg->latitude, msg->longitude, msg->altitude), &enu);

  geometry_msgs::msg::PoseStamped pose;
  pose.header = msg->header;
  pose.header.frame_id = "map";
  pose.pose.position.x = enu(0);
  pose.pose.position.y = enu(1);
  pose.pose.position.z = enu(2);

  // set gnss_stat
  if (pose.pose.position.x == 0.0 || pose.pose.position.y == 0.0 || pose.pose.position.z == 0.0)
  {
    gnss_stat_msg.data = false;
  }
  else
  {
    gnss_stat_msg.data = true;
  }

  double distance = sqrt(pow(pose.pose.position.y - _prev_pose.pose.position.y, 2) +
                         pow(pose.pose.position.x - _prev_pose.pose.position.x, 2));
  // std::cout << "distance : " << distance << std::endl;

  if (distance > 0.05)
  {
    yaw = atan2(pose.pose.position.y - _prev_pose.pose.position.y, pose.pose.position.x - _prev_pose.pose.position.x);
    // float a_1 = std::sqrt((pose.pose.position.x - _prev_pose.pose.position.x) * (pose.pose.position.x - _prev_pose.pose.position.x) + (pose.pose.position.y - _prev_pose.pose.position.y) * (pose.pose.position.y - _prev_pose.pose.position.y));
    // float a_2 = std::sqrt(dx * dx + dy * dy);
    // float cos = ((pose.pose.position.x - _prev_pose.pose.position.x) *dx + (pose.pose.position.y - _prev_pose.pose.position.y) * dy) / (a_1 * a_2);
    // std::cout << "a_1: " << a_1 << std::endl;
    // std::cout << "a_2: " << a_2 << std::endl;
    // std::cout << "dx: " << dx << std::endl;
    // std::cout << "dy: " << dy << std::endl;
    // std::cout << "cos: " << cos << std::endl;
    // float augular = std::acos(cos);
    // std::cout << "augular:" << augular << std::endl;
    // if (abs(augular) > 3)
    // {
    //   yaw = yaw - M_PI;
    // }
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, yaw);
    _quat = tf2::toMsg(orientation);
    _quat_old = _quat;
    dx = pose.pose.position.x - _prev_pose.pose.position.x;
    dy = pose.pose.position.y - _prev_pose.pose.position.y;
    _prev_pose = pose;
    _orientation_ready = true;
    initialize_ready = true;
    std::cout << "dx1: " << dx << std::endl;
    std::cout << "dy1: " << dy << std::endl;
  }
  else
  {
    _orientation_old_ready = true;
    geometry_msgs::msg::Quaternion temp = _quat_old;
    _quat_old = temp;
  }

  if (_orientation_ready)
  {
    //  pub pose
    pose.pose.orientation = _quat;

    // // 定义静态变量
    // static Eigen::Matrix4d transform_matrix(
    //     0.61608979, -0.78763759, -0.00777113, -3.48256211,
    //     0.78762641,  0.6161317,  -0.00513516, -1.76254284,
    //     0.00883269, -0.00295703, 0.99995662, -0.05768201,
    //     0,           0,           0,           1
    // );
    // // 将Pose消息转换为TF Transform
    // tf2::Transform tf_pose;
    // tf2::fromMsg(pose.pose, tf_pose);

    // // 应用变换矩阵
    // tf2::Pose transformed_pose = tf_pose * tf2::Pose(tf2::Matrix3x3(transform_matrix.topLeftCorner<3, 3>()), tf2::Vector3(transform_matrix.topRightCorner<3, 1>()));

    // static Eigen::Matrix4d transform_matrix(
    //     0.61608979, -0.78763759, -0.00777113, -3.48256211,
    //     0.78762641,  0.6161317,  -0.00513516, -1.76254284,
    //     0.00883269, -0.00295703, 0.99995662, -0.05768201,
    //     0.000,       0.000,      0.000,       1.000);

    Eigen::Affine3d transform1;
    transform1.linear() = Eigen::Matrix3d::Identity(); // 设置为单位矩阵
    // transform1.translation() << 5.37596529, -5.46160298, 0.05011102;
    // transform1.translation() << -7.66318131, 0.002697826, 0.08825404;
    // transform1.translation() << -2.06407439, -0.998522, 0; //徐工消防
    transform1.translation() << -0.26628961, -0.04052021, 0; //仿真场景

    // 如果你需要设置旋转矩阵
    Eigen::Matrix3d rotation_matrix;
    // rotation_matrix << 0.75062337, -0.85255263, 0.00261115,
    //                   0.68922307, 0.80357035, 0.58538066,
    //                   0.28530417, -0.58169091, 0.81070418;
    rotation_matrix << 0.7069172, -0.70729631, 0,
                      0.70729631, 0.7069172, 0,
                      0, 0, 1;
    transform1.linear() = rotation_matrix;

    // 转换为4x4矩阵
    Eigen::Matrix4d transform_matrix = transform1.matrix();

    // 从Eigen矩阵中提取平移向量
    double tx = transform_matrix(0, 3);
    double ty = transform_matrix(1, 3);
    double tz = transform_matrix(2, 3);

    // 创建tf2::Vector3对象
    tf2::Vector3 tf_translation(tx, ty, tz);

    // 从Eigen矩阵中提取旋转矩阵
    tf2::Matrix3x3 tf_rotation_matrix(
        transform_matrix(0, 0), transform_matrix(0, 1), transform_matrix(0, 2),
        transform_matrix(1, 0), transform_matrix(1, 1), transform_matrix(1, 2),
        transform_matrix(2, 0), transform_matrix(2, 1), transform_matrix(2, 2)
    );

    // 创建tf2::Quaternion对象
    tf2::Quaternion tf_rotation;
    tf_rotation_matrix.getRotation(tf_rotation);

    // 创建tf2::Transform对象
    tf2::Transform tf_transform2;
    tf_transform2.setOrigin(tf_translation);
    tf_transform2.setRotation(tf_rotation);

    // 将Pose消息转换为TF Transform
    tf2::Transform tf_pose;
    tf2::fromMsg(pose.pose, tf_pose);

    // 应用变换矩阵
    tf2::Transform transformed_pose;
    transformed_pose = tf_transform2 * tf_pose;

    // 将变换后的TF Transform转换回Pose消息
    geometry_msgs::msg::PoseStamped transformed_pose_msg;
    tf2::toMsg(transformed_pose, transformed_pose_msg.pose);

    // 保留原始消息的头部信息
    transformed_pose_msg.header = pose.header;

    nav_msgs::msg::Odometry odometry_pose;
    odometry_pose.header = pose.header;
    odometry_pose.pose.pose = transformed_pose_msg.pose;

    // pose_publisher->publish(pose);
    pose_publisher->publish(transformed_pose_msg);
    odometry_publisher->publish(odometry_pose);
    stat_publisher->publish(gnss_stat_msg);

    // publish the path
    nav_path_.header = pose.header;
    // nav_path_.poses.push_back(pose);
    nav_path_.poses.push_back(transformed_pose_msg);
    path_publisher->publish(nav_path_);

    //  pub tf

    tf2::Transform transform3;
    tf2::Quaternion q;
    // transform.setOrigin(tf2::Vector3(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z));
    // q.setRPY(0, 0, yaw);
    transform3.setOrigin(tf2::Vector3(transformed_pose_msg.pose.position.x, transformed_pose_msg.pose.position.y, transformed_pose_msg.pose.position.z));
    tf2::Quaternion q_1(transformed_pose_msg.pose.orientation.x, transformed_pose_msg.pose.orientation.y, transformed_pose_msg.pose.orientation.z, transformed_pose_msg.pose.orientation.w);
    tf2::Matrix3x3 m(q_1);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    q.setRPY(roll, pitch, yaw);
    transform3.setRotation(q);

    geometry_msgs::msg::TransformStamped tf_message;
    tf_message.header.stamp = msg->header.stamp;
    tf_message.header.frame_id = "map";
    tf_message.child_frame_id = "gps";
    tf_message.transform = tf2::toMsg(transform3);
    broadcaster->sendTransform(tf_message);
    _orientation_ready = false;

  }
  else if (_orientation_old_ready && initialize_ready)
  {
    //  pub pose
    pose.pose.orientation = _quat_old;

    // // 定义静态变量
    // static Eigen::Matrix4d transform_matrix(
    //     0.61608979, -0.78763759, -0.00777113, -3.48256211,
    //     0.78762641,  0.6161317,  -0.00513516, -1.76254284,
    //     0.00883269, -0.00295703, 0.99995662, -0.05768201,
    //     0,           0,           0,           1
    // );
    // // 将Pose消息转换为TF Transform
    // tf2::Transform tf_pose;
    // tf2::fromMsg(pose.pose, tf_pose);

    // // 应用变换矩阵
    // tf2::Pose transformed_pose = tf_pose * tf2::Pose(tf2::Matrix3x3(transform_matrix.topLeftCorner<3, 3>()), tf2::Vector3(transform_matrix.topRightCorner<3, 1>()));

    // static Eigen::Matrix4d transform_matrix(
    //     0.61608979, -0.78763759, -0.00777113, -3.48256211,
    //     0.78762641,  0.6161317,  -0.00513516, -1.76254284,
    //     0.00883269, -0.00295703, 0.99995662, -0.05768201,
    //     0.000,       0.000,      0.000,       1.000);

    Eigen::Affine3d transform1;
    transform1.linear() = Eigen::Matrix3d::Identity(); // 设置为单位矩阵
    // transform1.translation() << 5.37596529, -5.46160298, 0.05011102;
    // transform1.translation() << -7.66318131, 0.002697826, 0.08825404;
    // transform1.translation() << -2.06407439, -0.998522, 0; //徐工消防
    transform1.translation() << -0.26628961, -0.04052021, 0; //仿真场景

    // 如果你需要设置旋转矩阵
    Eigen::Matrix3d rotation_matrix;
    // rotation_matrix << 0.75062337, -0.85255263, 0.00261115,
    //                   0.68922307, 0.80357035, 0.58538066,
    //                   0.28530417, -0.58169091, 0.81070418;
    rotation_matrix << 0.7069172, -0.70729631, 0,
                      0.70729631, 0.7069172, 0,
                      0, 0, 1;
    transform1.linear() = rotation_matrix;

    // 转换为4x4矩阵
    Eigen::Matrix4d transform_matrix = transform1.matrix();

    // 从Eigen矩阵中提取平移向量
    double tx = transform_matrix(0, 3);
    double ty = transform_matrix(1, 3);
    double tz = transform_matrix(2, 3);

    // 创建tf2::Vector3对象
    tf2::Vector3 tf_translation(tx, ty, tz);

    // 从Eigen矩阵中提取旋转矩阵
    tf2::Matrix3x3 tf_rotation_matrix(
        transform_matrix(0, 0), transform_matrix(0, 1), transform_matrix(0, 2),
        transform_matrix(1, 0), transform_matrix(1, 1), transform_matrix(1, 2),
        transform_matrix(2, 0), transform_matrix(2, 1), transform_matrix(2, 2)
    );

    // 创建tf2::Quaternion对象
    tf2::Quaternion tf_rotation;
    tf_rotation_matrix.getRotation(tf_rotation);

    // 创建tf2::Transform对象
    tf2::Transform tf_transform2;
    tf_transform2.setOrigin(tf_translation);
    tf_transform2.setRotation(tf_rotation);

    // 将Pose消息转换为TF Transform
    tf2::Transform tf_pose;
    tf2::fromMsg(pose.pose, tf_pose);

    // 应用变换矩阵
    tf2::Transform transformed_pose;
    transformed_pose = tf_transform2 * tf_pose;

    // 将变换后的TF Transform转换回Pose消息
    geometry_msgs::msg::PoseStamped transformed_pose_msg;
    tf2::toMsg(transformed_pose, transformed_pose_msg.pose);

    // 保留原始消息的头部信息
    transformed_pose_msg.header = pose.header;

    nav_msgs::msg::Odometry odometry_pose;
    odometry_pose.header = pose.header;
    odometry_pose.pose.pose = transformed_pose_msg.pose;

    // pose_publisher->publish(pose);
    pose_publisher->publish(transformed_pose_msg);
    odometry_publisher->publish(odometry_pose);
    stat_publisher->publish(gnss_stat_msg);

    // publish the path
    nav_path_.header = pose.header;
    // nav_path_.poses.push_back(pose);
    nav_path_.poses.push_back(transformed_pose_msg);
    path_publisher->publish(nav_path_);

    //  pub tf

    tf2::Transform transform3;
    tf2::Quaternion q;
    // transform.setOrigin(tf2::Vector3(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z));
    // q.setRPY(0, 0, yaw);
    transform3.setOrigin(tf2::Vector3(transformed_pose_msg.pose.position.x, transformed_pose_msg.pose.position.y, transformed_pose_msg.pose.position.z));
    tf2::Quaternion q_1(transformed_pose_msg.pose.orientation.x, transformed_pose_msg.pose.orientation.y, transformed_pose_msg.pose.orientation.z, transformed_pose_msg.pose.orientation.w);
    tf2::Matrix3x3 m(q_1);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    q.setRPY(roll, pitch, yaw);
    transform3.setRotation(q);

    geometry_msgs::msg::TransformStamped tf_message;
    tf_message.header.stamp = msg->header.stamp;
    tf_message.header.frame_id = "map";
    tf_message.child_frame_id = "gps";
    tf_message.transform = tf2::toMsg(transform3);
    broadcaster->sendTransform(tf_message);
    _orientation_old_ready = false;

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

  RCLCPP_WARN(rclcpp::get_logger("gnss_localizer"), "load ori: %.8f,%.8f,%.8f", ori_lat, ori_lon, ori_alt);

  pose_publisher = node->create_publisher<geometry_msgs::msg::PoseStamped>("gnss_pose", 1000);
  stat_publisher = node->create_publisher<std_msgs::msg::Bool>("/gnss_stat", 1000);
  path_publisher = node->create_publisher<nav_msgs::msg::Path>("nav_path", 10);
  odometry_publisher = node->create_publisher<nav_msgs::msg::Odometry> ("gnss_odometry", 1000);

  auto gnss_pose_subscriber = node->create_subscription<sensor_msgs::msg::NavSatFix>("/fix", rclcpp::SensorDataQoS(), GNSSCallback);

  rclcpp::spin(node);
  pose_publisher.reset();
  broadcaster.reset();
  stat_publisher.reset();
  path_publisher.reset();
  odometry_publisher.reset();
  rclcpp::shutdown();
  return 0;
}