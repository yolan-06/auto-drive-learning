#include <pure_pursuit/Stanley_core.h>

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<waypoint_follower::StanleyNode>("stanley");
        node->run();
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("stanley"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
