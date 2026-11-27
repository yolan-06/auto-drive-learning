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

static FILE *gs_fp__nmea_time_record;
static FILE *gs_fp__devpvt_time_record;
static FILE *gs_fp__devimu_time_record;

static void nmea_sentence_callback(const chcnav::msg::String::ConstSharedPtr &msg);
static void devpvt_sentence_callback(const chcnav::msg::HcInspvatzcb::ConstSharedPtr &msg);
static void devimu_sentence_callback(const chcnav::msg::HcRawimub::ConstSharedPtr &msg);

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("record_msg_to_file");

    auto nmea_sentence_sub = node->create_subscription<chcnav::msg::String>("/chcnav/nmea_sentence", 1000, nmea_sentence_callback);
    auto devpvt_sentence_sub = node->create_subscription<chcnav::msg::HcInspvatzcb>("/chcnav/devpvt", 1000, devpvt_sentence_callback);
    auto devimu_sentence_sub = node->create_subscription<chcnav::msg::HcRawimub>("/chcnav/devimu", 1000, devimu_sentence_callback);

    const auto output_dir = node->declare_parameter<std::string>("output_dir", ".");
    const std::pair<const char *, FILE **> recordings[] = {
        {"nmea_sentence_record", &gs_fp__nmea_time_record},
        {"devpvt_sentence_record", &gs_fp__devpvt_time_record},
        {"devimu_sentence_record", &gs_fp__devimu_time_record},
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

static void nmea_sentence_callback(const chcnav::msg::String::ConstSharedPtr &msg)
{

    fprintf(gs_fp__nmea_time_record, "%s\n", msg->sentence.c_str());
}

static void devpvt_sentence_callback(const chcnav::msg::HcInspvatzcb::ConstSharedPtr &msg)
{
    fprintf(gs_fp__devpvt_time_record, "%lf,", rclcpp::Time(msg->header.stamp).seconds());
    fprintf(gs_fp__devpvt_time_record, "%lf,", msg->latitude);
    fprintf(gs_fp__devpvt_time_record, "%lf,", msg->longitude);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->altitude);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->undulation);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->enu_velocity.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->enu_velocity.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->enu_velocity.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->roll);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->pitch);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->yaw);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->enu_velocity_stdev[0]);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->enu_velocity_stdev[1]);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->enu_velocity_stdev[2]);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->euler_stdev[0]);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->euler_stdev[1]);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->euler_stdev[2]);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_angular_velocity.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_angular_velocity.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_angular_velocity.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_acceleration_without_g.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_acceleration_without_g.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_acceleration_without_g.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->speed);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->heading);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->heading2);
    fprintf(gs_fp__devpvt_time_record, "%d,", (msg->stat[1] << 4) + msg->stat[0]);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->age);
    fprintf(gs_fp__devpvt_time_record, "%d,", msg->ns);
    fprintf(gs_fp__devpvt_time_record, "%d,", msg->ns2);
    fprintf(gs_fp__devpvt_time_record, "%d,", msg->leaps);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->hdop);
    fprintf(gs_fp__devpvt_time_record, "%d,", msg->warning);
    fprintf(gs_fp__devpvt_time_record, "%d,", msg->sensor_used);

    fprintf(gs_fp__devpvt_time_record, "%f,", msg->raw_angular_velocity.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->raw_angular_velocity.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->raw_angular_velocity.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->raw_acceleration.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->raw_acceleration.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->raw_acceleration.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_acceleration.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_acceleration.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_acceleration.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_velocity.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_velocity.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vehicle_linear_velocity.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->pdop);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->vdop);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->tdop);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->gdop);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->ins2gnss_vector.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->ins2gnss_vector.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->ins2gnss_vector.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->ins2body_angle.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->ins2body_angle.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->ins2body_angle.z);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->gnss2body_vector.x);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->gnss2body_vector.y);
    fprintf(gs_fp__devpvt_time_record, "%f,", msg->gnss2body_vector.z);
    fprintf(gs_fp__devpvt_time_record, "%f", msg->gnss2body_angle_z);

    fprintf(gs_fp__devpvt_time_record, "\n");
}

static void devimu_sentence_callback(const chcnav::msg::HcRawimub::ConstSharedPtr &msg)
{
    fprintf(gs_fp__devimu_time_record, "%lf,", rclcpp::Time(msg->header.stamp).seconds());
    fprintf(gs_fp__devimu_time_record, "%lf,", msg->angular_velocity.x);
    fprintf(gs_fp__devimu_time_record, "%lf,", msg->angular_velocity.y);
    fprintf(gs_fp__devimu_time_record, "%lf,", msg->angular_velocity.z);
    fprintf(gs_fp__devimu_time_record, "%lf,", msg->angular_acceleration.x);
    fprintf(gs_fp__devimu_time_record, "%lf,", msg->angular_acceleration.y);
    fprintf(gs_fp__devimu_time_record, "%lf,", msg->angular_acceleration.z);
    fprintf(gs_fp__devimu_time_record, "%lf,", msg->temp);
    fprintf(gs_fp__devimu_time_record, "%d,", msg->err_status);
    fprintf(gs_fp__devimu_time_record, "%d", msg->yaw);

    fprintf(gs_fp__devimu_time_record, "\n");
}