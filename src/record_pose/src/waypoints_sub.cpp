#include <fstream>
#include <iomanip>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("waypoints_sub");
    const auto filename = node->declare_parameter<std::string>("output_file", "global_path.csv");
    const auto logger = node->get_logger();
    auto subscription = node->create_subscription<nav_msgs::msg::Path>(
        "safety_waypoints", 10, [filename, logger](nav_msgs::msg::Path::ConstSharedPtr path) {
            if (path->poses.empty()) {
                return;
            }
            std::ofstream output(filename);
            if (!output) {
                RCLCPP_ERROR(logger, "Cannot open %s", filename.c_str());
                return;
            }
            output << "x,y,z,yaw,velocity,change_flag\n" << std::fixed << std::setprecision(4);
            for (const auto & waypoint : path->poses) {
                const auto & position = waypoint.pose.position;
                output << position.x << ',' << position.y << ',' << position.z << ','
                       << tf2::getYaw(waypoint.pose.orientation) << ",0,0\n";
            }
        });
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
