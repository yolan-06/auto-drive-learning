#ifndef PURE_PURSUIT_PURE_PURSUIT_CORE_H
#define PURE_PURSUIT_PURE_PURSUIT_CORE_H

// ROS includes
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/path.hpp>

// C++ includes
#include <vector>

#include <pure_pursuit/new_pure_pursuit/pure_pursuit_new.h>
#include <pure_pursuit/new_pure_pursuit/pure_pursuit_viz_new.h>

namespace waypoint_follower
{
    enum class Mode : int32_t
    {
        waypoint,
        dialog,

        unknown = -1,
    };//定义枚举类

    template <class T>
    typename std::underlying_type<T>::type enumToInteger(T t)
    {
        return static_cast<typename std::underlying_type<T>::type>(t);
    }//创建模板函数获取枚举模式对应的值
    class PurePursuitNode : public rclcpp::Node
    {
    public:
        PurePursuitNode();//定义纯跟踪类的构造函数和析构函数
        ~PurePursuitNode();

        void run();
    private:
        PurePursuit pp_;//实例化纯跟踪类
        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub1_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub11_, pub12_, pub13_, pub14_, pub15_, pub18_, pub19_;
        rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub1_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub2_;

        const int LOOP_RATE_;  // processing frequency（定义处理频率）

        // variables
        bool is_linear_interpolation_, publishes_for_steering_robot_,//定义多个必要的成员变量
            add_virtual_end_waypoints_;
        bool is_waypoint_set_, is_pose_set_, is_velocity_set_;
        double current_linear_velocity_, command_linear_velocity_;
        double wheel_base_;
        int expand_size_{0};
        int32_t velocity_source_;          // 0 = waypoint, 1 = Dialog
        double const_lookahead_distance_;  // meter
        double const_velocity_;            // km/h
        double lookahead_distance_ratio_;
        // the next waypoint must be outside of this threshold.
        double minimum_lookahead_distance_;
        std::vector<geometry_msgs::msg::Pose> waypoints;

        void callbackFromCurrentPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);
        void callbackFromWayPoints(const nav_msgs::msg::Path::ConstSharedPtr& msg);
        void callbackFromCurrentVelocity(
            const geometry_msgs::msg::TwistStamped::ConstSharedPtr& msg);

        void initForROS();//定义初始化函数

        // functions
        void publishTwistStamped(
            const bool& can_get_curvature, const double& kappa) const;//定义发布控制命令函数
        void publishControlCommandStamped(
            const bool& can_get_curvature, const double& kappa) const;
        //   void publishDeviationCurrentPosition(
        //     const geometry_msgs::msg::Point& point,
        //     const std::vector<autoware_msgs::Waypoint>& waypoints) const;//定义发布当前位置偏移量函数
        //   void connectVirtualLastWaypoints(
        //     autoware_msgs::Lane* expand_lane, LaneDirection direction);//定义连接虚拟最终路点函数

        int getSgn() const;//获取标志位
        double computeLookaheadDistance() const;//计算前瞻量
        double computeCommandVelocity() const;//计算命令速度
        double computeCommandAccel() const;//计算命令加速度
        double computeAngularGravity(double velocity, double kappa) const;//计算角速度
    };
    double convertCurvatureToSteeringAngle(
    const double& wheel_base, const double& kappa);//将曲率转换为转角

    inline double kmph2mps(double velocity_kmph)//将Km/h转为m/s
    {
        return (velocity_kmph * 1000) / (60 * 60);
    }
} // namespace way


#endif  // PURE_PURSUIT_PURE_PURSUIT_CORE_H