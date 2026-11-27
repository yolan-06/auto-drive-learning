#ifndef PURE_PURSUIT_WAYPOINT_CSV_H
#define PURE_PURSUIT_WAYPOINT_CSV_H

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace waypoint_follower
{
inline void loadWaypointCsv(
    const std::string & path, std::vector<geometry_msgs::msg::Pose> & poses,
    std::vector<double> & speeds)
{
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("Cannot open waypoint CSV: " + path);
    }

    std::string line;
    std::getline(file, line);  // Header
    for (std::size_t row = 2; std::getline(file, line); ++row) {
        if (line.find_first_not_of(" \t\r") == std::string::npos) {
            continue;
        }
        std::istringstream input(line);
        double values[5];
        for (double & value : values) {
            std::string field;
            try {
                std::getline(input, field, ',');
                std::size_t consumed = 0;
                value = std::stod(field, &consumed);
                if (!std::isfinite(value) || field.find_first_not_of(" \t\r", consumed) != std::string::npos) {
                    throw std::invalid_argument("Invalid number");
                }
            } catch (const std::logic_error &) {
                throw std::runtime_error("Invalid waypoint at " + path + ":" + std::to_string(row));
            }
        }

        geometry_msgs::msg::Pose pose;
        pose.position.x = values[0];
        pose.position.y = values[1];
        pose.position.z = values[2];
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, values[3]);
        pose.orientation = tf2::toMsg(orientation);
        poses.push_back(pose);
        speeds.push_back(values[4] / 3.6);
    }

    if (poses.size() < 2) {
        throw std::runtime_error("Expected at least two waypoints in " + path);
    }
}
}  // namespace waypoint_follower

#endif
