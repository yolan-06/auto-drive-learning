#include <chcnav/msg/hc_sentence.hpp>
#include <chcnav/msg/hc_inspvatzcb.hpp>
#include <chcnav/msg/hc_rawimub.hpp>
#include <chcnav/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/string.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <tf2_ros/static_transform_broadcaster.h>

#include <filesystem>
#include <map>
#include <stdio.h>
#include <string>

using namespace std;

static FILE *gs_fp__hc_time_record;
static FILE *gs_fp__nmea_time_record;
static FILE *gs_fp__devpvt_time_record;
static FILE *gs_fp__devimu_time_record;

static void hc_sentence_callback(const chcnav::msg::HcSentence::ConstSharedPtr &msg);
static void nmea_sentence_callback(const chcnav::msg::String::ConstSharedPtr &msg);
static void devpvt_sentence_callback(const chcnav::msg::HcInspvatzcb::ConstSharedPtr &msg);
static void devimu_sentence_callback(const chcnav::msg::HcRawimub::ConstSharedPtr &msg);

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("time_uniformity_node");

    auto hc_sentence_sub = node->create_subscription<chcnav::msg::HcSentence>("/chcnav/hc_sentence", 1000, hc_sentence_callback);
    auto nmea_sentence_sub = node->create_subscription<chcnav::msg::String>("/chcnav/nmea_sentence", 1000, nmea_sentence_callback);
    auto devpvt_sentence_sub = node->create_subscription<chcnav::msg::HcInspvatzcb>("/chcnav/devpvt", 1000, devpvt_sentence_callback);
    auto devimu_sentence_sub = node->create_subscription<chcnav::msg::HcRawimub>("/chcnav/devimu", 1000, devimu_sentence_callback);

    const auto output_dir = node->declare_parameter<std::string>("output_dir", ".");
    const std::pair<const char *, FILE **> recordings[] = {
        {"hc_time_record", &gs_fp__hc_time_record},
        {"nmea_time_record", &gs_fp__nmea_time_record},
        {"devpvt_time_record", &gs_fp__devpvt_time_record},
        {"devimu_time_record", &gs_fp__devimu_time_record},
    };
    std::error_code error;
    std::filesystem::create_directories(output_dir, error);
    if (error)
    {
        RCLCPP_ERROR(node->get_logger(), "Cannot create output directory '%s': %s",
                     output_dir.c_str(), error.message().c_str());
        rclcpp::shutdown();
        return 1;
    }

    bool ready = true;
    for (const auto &[filename, recording] : recordings)
    {
        const auto path = std::filesystem::path(output_dir) / filename;
        *recording = fopen(path.c_str(), "w");
        if (!*recording)
        {
            RCLCPP_ERROR(node->get_logger(), "Cannot open recording file '%s'", path.c_str());
            ready = false;
            break;
        }
    }

    if (ready)
        rclcpp::spin(node);
    for (const auto &[filename, recording] : recordings)
    {
        if (*recording)
            fclose(*recording);
    }
    rclcpp::shutdown();
    return ready ? 0 : 1;
}

static void hc_sentence_callback(const chcnav::msg::HcSentence::ConstSharedPtr &msg)
{
    fprintf(gs_fp__hc_time_record, "%lf\n", rclcpp::Time(msg->header.stamp).seconds());
}

static void nmea_sentence_callback(const chcnav::msg::String::ConstSharedPtr &msg)
{
    fprintf(gs_fp__nmea_time_record, "%lf\n", rclcpp::Time(msg->header.stamp).seconds());
}

static void devpvt_sentence_callback(const chcnav::msg::HcInspvatzcb::ConstSharedPtr &msg)
{
    fprintf(gs_fp__devpvt_time_record, "%lf\n", rclcpp::Time(msg->header.stamp).seconds());
}

static void devimu_sentence_callback(const chcnav::msg::HcRawimub::ConstSharedPtr &msg)
{
    fprintf(gs_fp__devimu_time_record, "%lf\n", rclcpp::Time(msg->header.stamp).seconds());
}