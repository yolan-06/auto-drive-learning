#include <rclcpp/rclcpp.hpp>

// msgs insclude
#include <chcnav/msg/hc_sentence.hpp>
#include <chcnav/msg/int8_array.hpp>
#include <chcnav/msg/string.hpp>
#include "device_connector.hpp"
#include "hc_msg_parser.hpp"
#include "serial_common.hpp"
#include <std_msgs/msg/string.hpp>
#include "tcp_common.hpp"
#include "udp_common.hpp"

#include <string.h>
#include <string>

#include "file_common.hpp"

using namespace std;


int main(int argc, char **argv) try
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("hc_msg_parser_node");




    std::unique_ptr<hc__device_connector> device_connector;

    /*********************************************************
     * params parse
     *********************************************************/
    string type = ""; // 参数配置类型
    if ((type = node->declare_parameter("type", type)) == decltype(type){})
    {
        RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "chcnav: type is not set.");
        return -1;
    }

    int rate = 0; // 获取处理频率
    rate = node->declare_parameter<int>("rate", 1000);
    if (0 == rate)
        RCLCPP_INFO(rclcpp::get_logger("chcnav"), "rate [0], No message pub deal subscribe only");

    if (type.compare("serial") == 0)
    {
        // 如果参数配置为串口
        string port = "", parity = "";
        int baudrate = -1, databits = -1, stopbits = -1;

        if ((port = node->declare_parameter("port", port)) == decltype(port){})
        {
            RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "chcnav: port is not set.");
            return -1;
        }
        baudrate = node->declare_parameter<int>("baudrate", 115200);
        databits = node->declare_parameter<int>("databits", 8);
        stopbits = node->declare_parameter<int>("stopbits", 1);
        parity = node->declare_parameter<std::string>("parity", "None");

        RCLCPP_INFO(rclcpp::get_logger("chcnav"), "serial config port[%s] baudrate[%d] databits[%d] stopbits[%d] parity[%s] rate [%d]",
                 port.c_str(), baudrate, databits, stopbits, parity.c_str(), rate);

        device_connector = std::make_unique<serial_common>(port, baudrate, databits, stopbits, parity);
    }
    else if (type.compare("tcp") == 0)
    {
        string host = "";
        int port = 0;

        if ((host = node->declare_parameter("host", host)) == decltype(host){})
        {
            RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "chcnav: host is not set.");
            return -1;
        }

        if ((port = node->declare_parameter("port", port)) == decltype(port){})
        {
            RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "chcnav: port is not set.");
            return -1;
        }

        RCLCPP_INFO(rclcpp::get_logger("chcnav"), "tcp config host[%s] port[%d]", host.c_str(), port);

        device_connector = std::make_unique<tcp_common>(host, port);
    }
    else if (type.compare("file") == 0)
    {
        string path = "";
        if ((path = node->declare_parameter("path", path)) == decltype(path){})
        {
            RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "chcnav: path is not set.");
            return -1;
        }

        RCLCPP_INFO(rclcpp::get_logger("chcnav"), "file path[%s]", path.c_str());

        usleep(500 * 1000); // 很重要，等待其他节点都启动完毕再解析文件，不然会造成先解析文件，导致一些在别的节点启动前就被解析出的数据未处理。
        device_connector = std::make_unique<file_common>(path);
    }
    else if (type.compare("udp") == 0)
    {
        int port = 0;

        if ((port = node->declare_parameter("port", port)) == decltype(port){})
        {
            RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "chcnav: port is not set.");
            return -1;
        }

        RCLCPP_INFO(rclcpp::get_logger("chcnav"), "udp config port[%d]", port);

        device_connector = std::make_unique<udp_common>(port);
    }

    // 获取节点名
    if (!device_connector || rate < 0) {
        RCLCPP_ERROR(node->get_logger(), "Expected serial, TCP, UDP or file input and a nonnegative rate");
        return 1;
    }

    // 初始化信息解析节点
    hc__msg_parser_node parser_node(rate, device_connector.get(), node, node->get_name());

    if (parser_node.device_connector->connect() < 0 && type == "file") {
        RCLCPP_ERROR(node->get_logger(), "Cannot open protocol replay file");
        rclcpp::shutdown();
        return 1;
    }

    parser_node.node_start();
    rclcpp::shutdown();
    return 0;
}
catch (const std::exception &error)
{
    RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
}
