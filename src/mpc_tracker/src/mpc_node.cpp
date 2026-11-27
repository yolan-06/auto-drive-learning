#include <mpc_tracker/mpc_core.h>

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<mpc_tracker::MpcTrackerNode>();
        node->run();
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("mpc_tracker"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
