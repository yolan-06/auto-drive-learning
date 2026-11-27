#include "usb2can_core.h"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<USB2CAN::CAN_app>();
        node->run();
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("can_bridge"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
