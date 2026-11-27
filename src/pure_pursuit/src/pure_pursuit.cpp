#include <pure_pursuit/pure_pursuit.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>

namespace waypoint_follower
{

    PurePursuit::PurePursuit()//纯跟踪类构造函数定义
        : RADIUS_MAX_(9e10)
        , KAPPA_MIN_(1 / RADIUS_MAX_)
        , is_linear_interpolation_(false)
        , next_waypoint_number_(-1)
        , lookahead_distance_(0)
        , minimum_lookahead_distance_(6)
        , current_linear_velocity_(0)
    {
    }

    // Destructor
    PurePursuit::~PurePursuit()
    {
    }

    double PurePursuit::calTargetIndex() {
        std::vector<double>dists;
        for (int i = 0; i < waypoints2.size(); i++) {
            double dist = sqrt(pow(waypoints2[i].position.x-current_pose_.position.x,2)+pow(waypoints2[i].position.y-current_pose_.position.y,2));
            dists.push_back(dist);
        }
        return min_element(dists.begin(),dists.end())-dists.begin(); //返回vector最小元素的下标
    }

    tf2::Vector3 point2vector1(geometry_msgs::msg::Point point)
    {
        tf2::Vector3 vector(point.x, point.y, point.z);
        return vector;
    }

    double getPlaneDistance1(geometry_msgs::msg::Point target1, geometry_msgs::msg::Point target2)
    {
        tf2::Vector3 v1 = point2vector1(target1);
        v1.setZ(0);
        tf2::Vector3 v2 = point2vector1(target2);
        v2.setZ(0);
        return tf2::tf2Distance(v1, v2);
    }

    geometry_msgs::msg::Point calcRelativeCoordinate1(geometry_msgs::msg::Point point_msg, geometry_msgs::msg::Pose current_pose)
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

    bool getLinearEquation(geometry_msgs::msg::Point start, geometry_msgs::msg::Point end, double *a, double *b, double *c)
    {
        // (x1, y1) = (start.x, star.y), (x2, y2) = (end.x, end.y)
        double sub_x = std::fabs(start.x - end.x);
        double sub_y = std::fabs(start.y - end.y);
        double error = std::pow(10, -5);  // 0.00001

        if (sub_x < error && sub_y < error)
        {
            return false;
        }

        *a = end.y - start.y;
        *b = (-1) * (end.x - start.x);
        *c = (-1) * (end.y - start.y) * start.x + (end.x - start.x) * start.y;

        return true;
    }

    double getDistanceBetweenLineAndPoint(geometry_msgs::msg::Point point, double a, double b, double c)
    {
        double d = std::fabs(a * point.x + b * point.y + c) / std::sqrt(std::pow(a, 2) + std::pow(b, 2));

        return d;
    }

    inline double deg2rad(double _angle)
    {
        return _angle / 180.0 * M_PI;
    }

    tf2::Vector3 rotateUnitVector(tf2::Vector3 unit_vector, double degree)
    {
        tf2::Vector3 w1(cos(deg2rad(degree)) * unit_vector.getX() - sin(deg2rad(degree)) * unit_vector.getY(),
                        sin(deg2rad(degree)) * unit_vector.getX() + cos(deg2rad(degree)) * unit_vector.getY(), 0);
        tf2::Vector3 unit_w1 = w1.normalize();

        return unit_w1;
    }

    double PurePursuit::calcCurvature(geometry_msgs::msg::Point target) const//计算曲率
    {
        double kappa;
        double denominator = pow(getPlaneDistance1(target, current_pose_.position), 2);
        double numerator = 2 * calcRelativeCoordinate1(target, current_pose_).y;

    if (denominator != 0)
    {
        kappa = numerator / denominator;
    }
    else
    {
        if (numerator > 0)
        {
            kappa = KAPPA_MIN_;
        }
        else
        {
            kappa = -KAPPA_MIN_;
        }
    }
        RCLCPP_DEBUG(rclcpp::get_logger("path_tracker"), "kappa : %lf", kappa);
        return kappa;
    }

    bool PurePursuit::interpolateNextTarget(//通过线性插值获得下一目标跟踪点
    int next_waypoint, geometry_msgs::msg::Point* next_target) const
    {
        double ERROR = pow(10, -5);  // 0.00001

        int path_size = static_cast<int>(waypoints2.size());
        if (next_waypoint == path_size - 1)
        {
            *next_target = waypoints2.at(next_waypoint).position;
            return true;
        }
        double search_radius = lookahead_distance_;



        geometry_msgs::msg::Point zero_p;
        geometry_msgs::msg::Point end =
            waypoints2.at(next_waypoint).position;
        geometry_msgs::msg::Point start =
            waypoints2.at(next_waypoint - 1).position;

        // let the linear equation be "ax + by + c = 0"
        // if there are two points (x1,y1) , (x2,y2),
        // a = "y2-y1, b = "(-1) * x2 - x1" ,c = "(-1) * (y2-y1)x1 + (x2-x1)y1"
        double a = 0;
        double b = 0;
        double c = 0;
        double get_linear_flag = getLinearEquation(start, end, &a, &b, &c);
        if (!get_linear_flag)
            // std::cout << "start and end is the same" << std::endl;
            return false;

        // let the center of circle be "(x0,y0)", in my code ,
        // the center of circle is vehicle position
        // the distance  "d" between the foot of
        // a perpendicular line and the center of circle is ...
        //    | a * x0 + b * y0 + c |
        // d = -------------------------------
        //          √( a~2 + b~2)
        double d = getDistanceBetweenLineAndPoint(current_pose_.position, a, b, c);


        if (d > search_radius)
            // std::cout << "d > search_radius" << std::endl;
            return false;

        // unit vector of point 'start' to point 'end'
        tf2::Vector3 v((end.x - start.x), (end.y - start.y), 0);
        tf2::Vector3 unit_v = v.normalize();

        // normal unit vectors of v
        // rotate to counter clockwise 90 degree
        tf2::Vector3 unit_w1 = rotateUnitVector(unit_v, 90);
        // rotate to counter clockwise 90 degree
        tf2::Vector3 unit_w2 = rotateUnitVector(unit_v, -90);

        // the foot of a perpendicular line
        geometry_msgs::msg::Point h1;
        h1.x = current_pose_.position.x + d * unit_w1.getX();
        h1.y = current_pose_.position.y + d * unit_w1.getY();
        h1.z = current_pose_.position.z;

        geometry_msgs::msg::Point h2;
        h2.x = current_pose_.position.x + d * unit_w2.getX();
        h2.y = current_pose_.position.y + d * unit_w2.getY();
        h2.z = current_pose_.position.z;


        // check which of two foot of a perpendicular line is on the line equation
        geometry_msgs::msg::Point h;
        if (fabs(a * h1.x + b * h1.y + c) < ERROR)
        {
            h = h1;
        }
        else if (fabs(a * h2.x + b * h2.y + c) < ERROR)
        {
            h = h2;
        }
        else
        {
            // std::cout << "h_point error" << std::endl;
            return false;
        }

        // get intersection[s]
        // if there is a intersection
        if (d == search_radius)
        {
            *next_target = h;
            return true;
        }
        else
        {
            // if there are two intersection
            // get intersection in front of vehicle
            double s = sqrt(pow(search_radius, 2) - pow(d, 2));
            geometry_msgs::msg::Point target1;
            target1.x = h.x + s * unit_v.getX();
            target1.y = h.y + s * unit_v.getY();
            target1.z = current_pose_.position.z;

            geometry_msgs::msg::Point target2;
            target2.x = h.x - s * unit_v.getX();
            target2.y = h.y - s * unit_v.getY();
            target2.z = current_pose_.position.z;

            // displayLinePoint(a, b, c, target1, target2, h);  // debug tool

            // check intersection is between end and start
            double interval = getPlaneDistance1(end, start);
            if (getPlaneDistance1(target1, end) < interval)
            {
                *next_target = target1;
                return true;
            }
            else if (getPlaneDistance1(target2, end) < interval)
            {
                *next_target = target2;
                return true;
            }
            else
            {
                // std::cout << "can find target" << std::endl;
                RCLCPP_DEBUG_STREAM(rclcpp::get_logger("path_tracker"), "can find target");
                return false;
            }
        }
    }

    void PurePursuit::getNextWaypoint()
    {
        const int last = static_cast<int>(waypoints2.size()) - 1;
        for (int i = std::max(0, next_waypoint_number_); i < last; ++i)
        {
            if (getPlaneDistance1(waypoints2[i].position, current_pose_.position) > lookahead_distance_)
            {
                next_waypoint_number_ = i;
                return;
            }
        }
        // Keep following the last waypoint when the remaining path is shorter than lookahead.
        next_waypoint_number_ = last;
    }

    bool PurePursuit::hasReachedGoal(double tolerance) const
    {
        return !waypoints2.empty()
            && next_waypoint_number_ == static_cast<int>(waypoints2.size()) - 1
            && getPlaneDistance1(waypoints2.back().position, current_pose_.position) <= tolerance;
    }

    bool PurePursuit::hasPassedGoal() const
    {
        if (waypoints2.size() < 2 ||
            next_waypoint_number_ != static_cast<int>(waypoints2.size()) - 1)
        {
            return false;
        }
        const auto & end = waypoints2.back().position;
        const auto & before_end = waypoints2[waypoints2.size() - 2].position;
        const auto & current = current_pose_.position;
        return (current.x - end.x) * (end.x - before_end.x)
             + (current.y - end.y) * (end.y - before_end.y) > 0.0;
    }

    bool PurePursuit::canGetCurvature(double* output_kappa)//判断是否能正常求解曲率
    {
        // search next waypoint
        getNextWaypoint();//获取下一路径点，若下一路径点索引为-1则代表未找到下一路径点
        // std::cout << "*************" << next_waypoint_number_ << "*****************" << std::endl;
        if (next_waypoint_number_ == -1)
        {
            RCLCPP_DEBUG(rclcpp::get_logger("path_tracker"), "lost next waypoint");
            return false;
        }
        // check whether curvature is valid or not
        bool is_valid_curve = false;//将有效曲率标志位置为false
        for (const auto& el : waypoints2)//遍历当前路径点，判断当前路径点中是否有与当前整车位姿相距距离超过最小前瞻量的路径点
        {
            if (getPlaneDistance1(el.position, current_pose_.position)
            > minimum_lookahead_distance_)
            {
            is_valid_curve = true;
            break;
            }
        }
        if (!is_valid_curve)
        {
            return false;
        }
        // if is_linear_interpolation_ is false or next waypoint is first or last
        if (!is_linear_interpolation_ || next_waypoint_number_ == 0 ||
            next_waypoint_number_ == (static_cast<int>(waypoints2.size() - 1)))//如果不进行线性插值或下一路径点为第一路径点或最终路径点
        {
            next_target_position_ =
            waypoints2.at(next_waypoint_number_).position;//将目标点直接设置为下一路径点
            *output_kappa = calcCurvature(next_target_position_);//计算相关曲率
            return true;
        }

        // linear interpolation and calculate angular velocity
        bool interpolation =
            interpolateNextTarget(next_waypoint_number_, &next_target_position_);//进行线性插值，并判断线性插值是否成功，若失败则向终端发送失去目标点信息

        if (!interpolation)
        {
            // std::cout << "++++++++++++++++++++++++++++++++" << std::endl;
            // next_target_position_ = waypoints2.at(next_waypoint_number_).position;
            RCLCPP_DEBUG_STREAM(rclcpp::get_logger("path_tracker"), "lost target! ");
            return false;//返回不能正确计算曲率的信息
        }


        *output_kappa = calcCurvature(next_target_position_);//利用线性插值获得下一目标位姿，计算曲率，并返回能够正确计算曲率的信息
        return true;
    }
}