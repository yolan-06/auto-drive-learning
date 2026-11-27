#include <pure_pursuit/new_pure_pursuit/pure_pursuit_core_new.h>

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<waypoint_follower::PurePursuitNode>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
