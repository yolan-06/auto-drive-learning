#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <array>
#include <fstream>
#include <vector>

class TwistRecorder : public rclcpp::Node
{
public:
    TwistRecorder() : Node("test_pub_old")
    {
        cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1000);
        twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            "/twist_raw", rclcpp::SensorDataQoS(),
            [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) { on_twist(*msg); });
        pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/gnss_pose", rclcpp::SensorDataQoS(),
            [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { on_pose(*msg); });
    }

    void write_recordings() const
    {
        std::ofstream pose_file("testfile.xls");
        for (const auto &[x, y, yaw] : poses_)
            pose_file << x << '\t' << y << '\t' << yaw << '\n';

        std::ofstream speed_file("testfile5.xls");
        for (const auto &[left, right] : wheel_speeds_)
            speed_file << left << '\t' << right << '\n';
    }

private:
    void on_twist(const geometry_msgs::msg::TwistStamped &msg)
    {
        geometry_msgs::msg::Twist command;
        command.linear.x = msg.twist.linear.x;
        command.angular.z = msg.twist.angular.z;
        const double speed_delta = 2.3 / 2 * command.angular.z;
        wheel_speeds_.push_back({
            static_cast<float>(command.linear.x - speed_delta),
            static_cast<float>(command.linear.x + speed_delta),
        });
        cmd_vel_->publish(command);
    }

    void on_pose(const geometry_msgs::msg::PoseStamped &msg)
    {
        tf2::Quaternion orientation;
        tf2::fromMsg(msg.pose.orientation, orientation);
        double roll, pitch, yaw;
        tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
        poses_.push_back({
            static_cast<float>(msg.pose.position.x),
            static_cast<float>(msg.pose.position.y),
            static_cast<float>(yaw),
        });
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    std::vector<std::array<float, 3>> poses_;
    std::vector<std::array<float, 2>> wheel_speeds_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto recorder = std::make_shared<TwistRecorder>();
    rclcpp::spin(recorder);
    rclcpp::shutdown();
    recorder->write_recordings();
    return 0;
}
