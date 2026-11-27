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
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <sensor_msgs/msg/imu.hpp>

// *** 修改 ***
// 包含在 record_pose 包内定义的 ecu.h 头文件
#include <can_msgs/msg/ecu.hpp>

using namespace std;

class sub_pub : public rclcpp::Node
{
private:
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub1;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub2;
    rclcpp::Publisher<can_msgs::msg::Ecu>::SharedPtr pub1;
    vector<float> a;
    vector<float> b;
    vector<float> a1;
    int i=0;
    int k2=0;
    vector<float> vl;
    vector<float> vr;

public:
    sub_pub() : rclcpp::Node("test_pub")
    {
        sub1 = create_subscription<geometry_msgs::msg::TwistStamped>("/twist_raw", rclcpp::SensorDataQoS(), [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) { Callback(msg); });
        sub2 = create_subscription<geometry_msgs::msg::PoseStamped>("/gnss_pose", rclcpp::SensorDataQoS(), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { Callback2(msg); });
        
        // *** 修改 ***
        // 发布的消息类型为 can_msgs::msg::Ecu
        pub1 = create_publisher<can_msgs::msg::Ecu>("/ecu",1000);
    }

    void Callback(const geometry_msgs::msg::TwistStamped::ConstSharedPtr &p1);
    void Callback2(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &p2);
    void outfile();
    void outfile5();
};

void sub_pub::Callback(const geometry_msgs::msg::TwistStamped::ConstSharedPtr &p1)
{
    // *** 修改 ***
    // 创建的消息实例类型为 can_msgs::msg::Ecu
    can_msgs::msg::Ecu ecu_msg;

    ecu_msg.header.stamp = now();
    ecu_msg.header.frame_id = "base_link";

    ecu_msg.motor = p1->twist.linear.x * 3.6;

    if (p1->twist.angular.z != 0)
    {
        double radius = p1->twist.linear.x / p1->twist.angular.z;
        if (radius != 0)
        {
            ecu_msg.steer = - atan(0.9 / radius) / 3.1415926 * 180;
        }
        else
        {
            ecu_msg.steer = 0.0;
        }
    }
    else
    {
        ecu_msg.steer = 0.0;
    }

    if (p1->twist.linear.x > 0)
    {
        ecu_msg.brake = false;
        ecu_msg.shift = 1;
    }
    else
    {
        ecu_msg.brake = true;
        ecu_msg.shift = 2;
    }
    
    pub1->publish(ecu_msg);
}

void sub_pub::Callback2(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &p2)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = p2->pose.position.x;
    pose.position.y = p2->pose.position.y;
    a.push_back(pose.position.x);
    b.push_back(pose.position.y);
    geometry_msgs::msg::Quaternion quat;
    quat = p2->pose.orientation;
    tf2::Quaternion quat2;
    tf2::fromMsg(quat, quat2);
    double roll, pitch, yaw;
    tf2::Matrix3x3(quat2).getRPY(roll, pitch, yaw);
    a1.push_back(yaw);
    i++;
}

void sub_pub::outfile()
{
    string name = "testfile.xls";
    ofstream outfile(name);
    for (int j = 0; j < i; j++)
    {
        outfile<<a[j]<<'\t'<<b[j]<<'\t'<<a1[j]<<'\n';
    }
}

void sub_pub::outfile5()
{
    string name = "testfile5.xls";
    ofstream outfile(name);
    for (int j4 = 0; j4 < k2; j4++)
    {
        outfile << vl[j4] << '\t' << vr[j4] << '\n' ;
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto sp = std::make_shared<sub_pub>();
    rclcpp::spin(sp);
    rclcpp::shutdown();
    sp->outfile();
    sp->outfile5();
    return 0;
}