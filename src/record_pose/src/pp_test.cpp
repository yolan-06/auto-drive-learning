#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <cmath>
#include <std_msgs/msg/float64.hpp>
#include <cstdlib>
#include <math.h>
// #include <pcl/point_cloud.h>
// #include <pcl_conversions/pcl_conversions.h>
// #include <sensor_msgs/msg/point_cloud2.hpp>
// #include <pcl/io/pcd_io.h>
// #include <pcl/point_types.h>
using namespace std;

void callTwist(const geometry_msgs::msg::TwistStamped::ConstSharedPtr &v);
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub1;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("pp_test");
    pub1 = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1000);
    auto sub2 = node->create_subscription<geometry_msgs::msg::TwistStamped>("/twist_cmd", 1000, callTwist);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

void callTwist(const geometry_msgs::msg::TwistStamped::ConstSharedPtr &v)
{
    geometry_msgs::msg::Twist a;
    a.linear.x = v->twist.linear.x;
    a.angular.z = v->twist.angular.z;
    pub1->publish(a);
    // cout << v->linear.x << "      " << v->angular.z << endl;
}