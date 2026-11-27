/*
 * Copyright 2015-2019 Autoware Foundation. All rights reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <string>//包含一些必要的头文件
#include <vector>
#include <pure_pursuit/new_pure_pursuit/pure_pursuit_viz_new.h>
#include <tf2_eigen/tf2_eigen.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <geometry_msgs/msg/point.hpp>

namespace waypoint_follower
{

tf2::Vector3 point2vector(geometry_msgs::msg::Point point)
{
  tf2::Vector3 vector(point.x, point.y, point.z);
  return vector;
}

inline double deg2rad(double _angle)
{
  return _angle / 180.0 * M_PI;
}

geometry_msgs::msg::Point calcRelativeCoordinate(geometry_msgs::msg::Point point_msg, geometry_msgs::msg::Pose current_pose)
{
  tf2::Transform inverse;
  tf2::fromMsg(current_pose, inverse);
  tf2::Transform transform = inverse.inverse();

  tf2::Vector3 p;
  tf2::fromMsg(point_msg, p);
  tf2::Vector3 tf_p = transform * p;
  geometry_msgs::msg::Point tf_point_msg;
  tf2::toMsg(tf_p, tf_point_msg);

  return tf_point_msg;
}

double getPlaneDistance(geometry_msgs::msg::Point target1, geometry_msgs::msg::Point target2)
{
  tf2::Vector3 v1 = point2vector(target1);
  v1.setZ(0);
  tf2::Vector3 v2 = point2vector(target2);
  v2.setZ(0);
  return tf2::tf2Distance(v1, v2);
}

geometry_msgs::msg::Point rotatePoint(geometry_msgs::msg::Point point, double degree)
{
  geometry_msgs::msg::Point rotate;
  rotate.x = cos(deg2rad(degree)) * point.x - sin(deg2rad(degree)) * point.y;
  rotate.y = sin(deg2rad(degree)) * point.x + cos(deg2rad(degree)) * point.y;

  return rotate;
}

geometry_msgs::msg::Point calcAbsoluteCoordinate(geometry_msgs::msg::Point point_msg, geometry_msgs::msg::Pose current_pose)
{
  tf2::Transform inverse;
  tf2::fromMsg(current_pose, inverse);

  tf2::Vector3 p;
  tf2::fromMsg(point_msg, p);
  tf2::Vector3 tf_p = inverse * p;
  geometry_msgs::msg::Point tf_point_msg;
  tf2::toMsg(tf_p, tf_point_msg);
  return tf_point_msg;
}

const std::string MAP_FRAME = "map";
// display the next waypoint by markers.
visualization_msgs::msg::Marker displayNextWaypoint(geometry_msgs::msg::Point position)//定义显示下一路径点的具体实现方式
{
  visualization_msgs::msg::Marker marker;//定义可视化消息Maker
  marker.header.frame_id = MAP_FRAME;
  marker.ns = "next_waypoint_marker";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position = position;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.color.a = 1.0;
  marker.color.r = 0.0;
  marker.color.g = 0.0;
  marker.color.b = 1.0;
  marker.frame_locked = true;
  return marker;
}

visualization_msgs::msg::Marker displayallWaypoints(const std::vector<geometry_msgs::msg::Pose>& waypoints)//定义显示下一路径点的具体实现方式
{
  visualization_msgs::msg::Marker marker;//定义可视化消息Maker
  marker.header.frame_id = MAP_FRAME;
  marker.ns = "all_waypoints_marker";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.points.resize(waypoints.size());
  for (int i = 0; i < waypoints.size()-1; i++)
  {
    marker.points[i] = waypoints[i].position;
  }

  marker.scale.x = 0.05;
  marker.scale.y = 0.05;
  marker.scale.z = 0;
  marker.color.a = 1.0;
  marker.color.r = 0.0;
  marker.color.g = 0.0;
  marker.color.b = 1.0;
  marker.frame_locked = true;
  return marker;
}

// display the next target by markers.
visualization_msgs::msg::Marker displayNextTarget(geometry_msgs::msg::Point target)//定义显示下一目标点的函数具体实现方式
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = MAP_FRAME;
  marker.ns = "next_target_marker";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position = target;
  std_msgs::msg::ColorRGBA green;
  green.a = 1.0;
  green.b = 0.0;
  green.r = 0.0;
  green.g = 1.0;
  marker.color = green;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.frame_locked = true;
  return marker;
}

visualization_msgs::msg::Marker displayExpandWaypoints(const std::vector<geometry_msgs::msg::Pose>& waypoints, int size)
{
  visualization_msgs::msg::Marker marker;
  if (size <= 0 || waypoints.size() == 0)//若函数形参size小于0，或者路径点大小为0，则返回maker不再进行后续操作
  {
    return marker;
  }
  marker.header.frame_id = MAP_FRAME;
  marker.ns = "expand_waypoints_marker";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::POINTS;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.points.resize(size);
  for (auto& el : marker.points)
  {
    const int idx = &el - &marker.points[0];
    el = waypoints[waypoints.size() - idx - 1].position;
  }
  std_msgs::msg::ColorRGBA blue;
  blue.a = 1.0;
  blue.b = 1.0;
  blue.r = 0.0;
  blue.g = 0.0;
  marker.color = blue;
  marker.scale.x = 0.2;
  marker.scale.y = 0.2;
  marker.scale.z = 0.2;
  marker.frame_locked = true;
  return marker;
}

double calcRadius(geometry_msgs::msg::Point target, geometry_msgs::msg::Pose current_pose)//计算所要跟踪路径的半径
{
  double radius;
  double denominator = 2 * calcRelativeCoordinate(target, current_pose).y;
  double numerator = pow(getPlaneDistance(target, current_pose.position), 2);

  if (denominator != 0)
    radius = numerator / denominator;
  else
    radius = 0;

  // RCLCPP_INFO(rclcpp::get_logger("pure_pursuit_new"), "radius : %lf", radius);
  return radius;
}

// generate the locus of pure pursuit
std::vector<geometry_msgs::msg::Point> generateTrajectoryCircle(geometry_msgs::msg::Point target,
                                                           geometry_msgs::msg::Pose current_pose)//生成行驶路径轨迹圆
{
  std::vector<geometry_msgs::msg::Point> traj_circle_array;
  double radius = calcRadius(target, current_pose);
  double range = M_PI / 8;
  double increment = 0.01;

  for (double i = 0; i < range; i += increment)
  {
    // calc a point of circumference
    geometry_msgs::msg::Point p;
    p.x = radius * cos(i);
    p.y = radius * sin(i);

    // transform to (radius,0)
    geometry_msgs::msg::Point relative_p;
    relative_p.x = p.x - radius;
    relative_p.y = p.y;

    // rotate -90°
    geometry_msgs::msg::Point rotate_p = rotatePoint(relative_p, -90);

    // transform to vehicle plane
    geometry_msgs::msg::Point tf_p = calcAbsoluteCoordinate(rotate_p, current_pose);

    traj_circle_array.push_back(tf_p);
  }

  // reverse vector
  std::reverse(traj_circle_array.begin(), traj_circle_array.end());

  for (double i = 0; i > (-1) * range; i -= increment)
  {
    // calc a point of circumference
    geometry_msgs::msg::Point p;
    p.x = radius * cos(i);
    p.y = radius * sin(i);

    // transform to (radius,0)
    geometry_msgs::msg::Point relative_p;
    relative_p.x = p.x - radius;
    relative_p.y = p.y;

    // rotate -90°
    geometry_msgs::msg::Point rotate_p = rotatePoint(relative_p, -90);

    // transform to vehicle plane
    geometry_msgs::msg::Point tf_p = calcAbsoluteCoordinate(rotate_p, current_pose);

    traj_circle_array.push_back(tf_p);
  }

  return traj_circle_array;
}
// display the locus of pure pursuit by markers.
visualization_msgs::msg::Marker displayTrajectoryCircle(std::vector<geometry_msgs::msg::Point> traj_circle_array)
{
  visualization_msgs::msg::Marker traj_circle;
  traj_circle.header.frame_id = MAP_FRAME;
  traj_circle.ns = "trajectory_circle_marker";
  traj_circle.id = 0;
  traj_circle.type = visualization_msgs::msg::Marker::LINE_STRIP;
  traj_circle.action = visualization_msgs::msg::Marker::ADD;

  std_msgs::msg::ColorRGBA white;
  white.a = 1.0;
  white.b = 1.0;
  white.r = 1.0;
  white.g = 1.0;
  //
  for (auto el : traj_circle_array)
    for (std::vector<geometry_msgs::msg::Point>::iterator it = traj_circle_array.begin(); it != traj_circle_array.end();
         it++)
    {
      // traj_circle.points.push_back(*it);
      traj_circle.points.push_back(el);
      traj_circle.colors.push_back(white);
    }

  traj_circle.scale.x = 0.1;
  traj_circle.color.a = 0.3;
  traj_circle.color.r = 1.0;
  traj_circle.color.g = 0.0;
  traj_circle.color.b = 0.0;
  traj_circle.frame_locked = true;
  return traj_circle;
}

// display the search radius by markers.
visualization_msgs::msg::Marker displaySearchRadius(geometry_msgs::msg::Point current_pose, double search_radius)//定义显示搜索圆函数的具体方式
{
  visualization_msgs::msg::Marker marker;//定义maker变量
  marker.header.frame_id = MAP_FRAME;
  marker.ns = "search_radius_marker";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position = current_pose;
  marker.scale.x = search_radius * 2;
  marker.scale.y = search_radius * 2;
  marker.scale.z = 1.0;
  marker.color.a = 0.1;
  marker.color.r = 1.0;
  marker.color.g = 0.0;
  marker.color.b = 0.0;
  marker.frame_locked = true;
  return marker;
}
/*
// debug tool for interpolateNextTarget
void displayLinePoint(double a, double b, double c, geometry_msgs::msg::Point target, geometry_msgs::msg::Point target2,
                      geometry_msgs::msg::Point target3)
{
  visualization_msgs::msg::Marker line;
  line.header.frame_id = MAP_FRAME;
  line.ns = "line_marker";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;

  std_msgs::msg::ColorRGBA white;
  white.a = 1.0;
  white.b = 1.0;
  white.r = 1.0;
  white.g = 1.0;

  for (int i = -100000; i < 100000;)
  {
    geometry_msgs::msg::Point p;
    if (fabs(a) < ERROR)  // linear equation y = n
    {
      p.y = (-1) * c / b;
      p.x = i;
    }
    else if (fabs(b) < ERROR)  // linear equation x = n
    {
      p.x = (-1) * c / a;
      p.y = i;
    }
    else
    {
      p.x = i;
      p.y = (-1) * (a * p.x + c) / b;
    }
    p.z = _current_pose.pose.position.z;
    line.points.push_back(p);
    i += 5000;
  }

  line.scale.x = 0.3;
  line.color = white;
  line.frame_locked = true;
  _line_point_pub.publish(line);

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = MAP_FRAME;
  marker.ns = "target_marker";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  // marker.pose.position = target;
  marker.points.push_back(target);
  std_msgs::msg::ColorRGBA green;
  green.a = 1.0;
  green.b = 0.0;
  green.r = 0.0;
  green.g = 1.0;
  marker.colors.push_back(green);
  marker.points.push_back(target2);
  std_msgs::msg::ColorRGBA yellow;
  yellow.a = 1.0;
  yellow.b = 0.0;
  yellow.r = 1.0;
  yellow.g = 1.0;
  marker.colors.push_back(yellow);
  marker.points.push_back(target3);
  std_msgs::msg::ColorRGBA color;
  color.a = 1.0;
  color.b = 1.0;
  color.r = 0.0;
  color.g = 1.0;
  marker.colors.push_back(color);

  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.frame_locked = true;
  _line_point_pub.publish(marker);
}
 */
}  // namespace waypoint_follower
