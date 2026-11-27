#include <pure_pursuit/pure_pursuit_core.h>

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<waypoint_follower::PurePursuitNode>("pure_pursuit");
        node->run();
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("pure_pursuit"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
