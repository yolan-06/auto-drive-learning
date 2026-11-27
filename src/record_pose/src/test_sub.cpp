#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("vehicle_command_monitor");
    const auto logger = node->get_logger();
    auto subscription = node->create_subscription<geometry_msgs::msg::TwistStamped>(
        "twist_raw", rclcpp::SensorDataQoS(),
        [logger](geometry_msgs::msg::TwistStamped::ConstSharedPtr message) {
            RCLCPP_INFO(logger, "%.2f,%.2f", message->twist.linear.x, message->twist.angular.z);
        });
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
