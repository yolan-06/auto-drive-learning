#include <pure_pursuit/waypoint_csv.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <pure_pursuit/LQR_core.h>
#include <vector>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <visualization_msgs/msg/marker.hpp>
#include <cmath>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace
{
    inline double kmph2mps(double kmph)
    {
        return kmph * 1000.0 / 3600.0;
    }
}

namespace waypoint_follower
{
    // Constructor
    LQRNode::LQRNode(const std::string & node_name)//定义纯跟踪节点类的构造函数的具体实现
        : rclcpp::Node(node_name)//给各成员变量赋初始值
        , LQR_(100)
        , ugv()
        , LOOP_RATE_(30)
        , is_waypoint_set_(false)
        , is_pose_set_(false)
        , is_velocity_set_(false)
        , current_linear_velocity_(0)
        , command_linear_velocity_(0)
        //direction_(LaneDirection::Forward)
        , velocity_source_(-1)
        // , const_lookahead_distance_(4.0)
        , const_velocity_(5.0)
        , k(3.0)
        // , lookahead_distance_ratio_(2.0)
        // , minimum_lookahead_distance_(6.0)
    {
        initForROS();//初始化ROS节点
        // health_checker_ptr_ =
        //     std::make_shared<autoware_health_checker::HealthChecker>(nh_, private_nh_);//nh_专门用于定义发布者和订阅者变量，private_nh_专门用于定义配置参数
        // health_checker_ptr_->ENABLE();//启动智能指针
        // initialize for PurePursuit
        // stan_.setLinearInterpolationParameter(is_linear_interpolation_);//设置是否进行线性插值标志位参数
    }

    // Destructor
    LQRNode::~LQRNode()//定义纯跟踪节点类析构函数的具体实现
    {
    }
    void LQRNode::initForROS()//初始化ROS函数的具体实现
    {
        // ros parameter settings
        velocity_source_ = declare_parameter("velocity_source", 0);//对纯跟踪算法的一些配置参数进行赋值
        is_linear_interpolation_ = declare_parameter("is_linear_interpolation", true);
        publishes_for_steering_robot_ = declare_parameter("publishes_for_steering_robot", false);
        add_virtual_end_waypoints_ = declare_parameter("add_virtual_end_waypoints", false);
        // const_lookahead_distance_ = declare_parameter("const_lookahead_distance", 4.0);
        const_velocity_ = declare_parameter("const_velocity", 5.0);
        k = declare_parameter("k_stanley", 3.0);
        // lookahead_distance_ratio_ = declare_parameter("lookahead_ratio", 2.0);
        // private_nh_.param(
        //     "minimum_lookahead_distance", minimum_lookahead_distance_, 6.0);
        wheel_base_ = declare_parameter("wheel_base", 2.7);

        // setup subscriber设置订阅者
        // sub1_ = nh_.subscribe("final_waypoints", 10,
        //     &StanleyNode::callbackFromWayPoints, this);
        sub2_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "gnss_pose", rclcpp::SensorDataQoS(),
            [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
                callbackFromCurrentPose(msg);
            });
        // sub3_ = nh_.subscribe("config/waypoint_follower", 10,
        //     &StanleyNode::callbackFromConfig, this);
        // sub4_ = nh_.subscribe("gnss_velocity", 10,
        //     &StanleyNode::callbackFromCurrentVelocity, this);

        // setup publisher设置发布者
        pub1_ = create_publisher<geometry_msgs::msg::TwistStamped>("twist_raw", 10);
        // pub2_ = create_publisher<autoware_msgs::ControlCommandStamped>("ctrl_raw", 10);
        pub11_ = create_publisher<visualization_msgs::msg::Marker>("next_waypoint_mark", 10);
        pub12_ = create_publisher<visualization_msgs::msg::Marker>("next_target_mark", 10);
        pub13_ = create_publisher<visualization_msgs::msg::Marker>("search_circle_mark", 10);
        // debug tool
        pub14_ = create_publisher<visualization_msgs::msg::Marker>("line_point_mark", 10);
        pub15_ =
            create_publisher<visualization_msgs::msg::Marker>("trajectory_circle_mark", 10);
        // pub16_ = create_publisher<std_msgs::msg::Float32>("angular_gravity", 10);
        // pub17_ = create_publisher<std_msgs::msg::Float32>("deviation_of_current_position", 10);
        pub18_ =
            create_publisher<visualization_msgs::msg::Marker>("expanded_waypoints_mark", 10);
        pub19_ = create_publisher<visualization_msgs::msg::Marker>("all_waypoints_mark", 10);
        // // pub7_ = nh.advertise<std_msgs::msg::Bool>("wf_stat", 0);
    }

    void LQRNode::run()
    {
        const auto path = declare_parameter(
            "waypoints_file", ament_index_cpp::get_package_share_directory("pure_pursuit")
                + "/paths/global_path_with_velocity.csv");
        loadWaypointCsv(path, waypoints, waypoint_velocities_);
        if (waypoints.size() < 3) {
            throw std::runtime_error("LQR requires at least three waypoints in " + path);
        }
        LQR_.setwatpoints(waypoints);

        rclcpp::Rate loop_rate(LOOP_RATE_);
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(get_node_base_interface());
        while (rclcpp::ok())
        {
            const auto start_time = now();
            executor.spin_some();
            if (!is_pose_set_)//如果位置、路径点和速度三者中的任一变量没有设置则向终端发布警示信息
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for gnss_pose");
                // std::cout << "waypoints.size()" << std::endl;
                // for (int i = 0; i < waypoints.size(); i++)
                // {
                //     std::cout << waypoints[i].position.x << "---" << waypoints[i].position.y << "---" << waypoints[i].position.z << std::endl;
                // }
                loop_rate.sleep();
                continue;//跳出单次循环，忽略后面程序，直接进入下一次循环
            }
            // std::cout << "waypoints.size()" << std::endl;
            // LQR_.set_k_parameter(k);//设置控制参数
            // MatrixXd Q(3,3);
            // Q<<200,0,0,
            //         0,200,0,
            //         0,0,100;
            // MatrixXd R(2,2);
            // R<<0.05,0.0,
            //         0.0,0.2;

            // LQR_.set_v_parameter(computeCommandVelocity());
            // LQR_.set_L_parameter(wheel_base_);//设置控制参数
            vector<double>one_trial = LQR_.calTargetIndex();
            double k = one_trial[1],ref_yaw = one_trial[2], s0=one_trial[3], k1=one_trial[4];
            // stan_.setMinimumLookaheadDistance(minimum_lookahead_distance_);//设置最小前瞻量
            double kappa = 0;//初始化曲率

            // --- 新增的自适应Q、R矩阵调整逻辑 ---

            // // // 1. 定义基础值和调节增益 (这些参数需要根据实际车辆进行精细调整)
            // double base_q_xy = 150.0;     // 直线行驶时对位置误差的基础惩罚
            // double gain_q_xy = 500.0;     // 随曲率增加的位置误差惩罚增益
            // double base_q_yaw = 100.0;      // 直线行驶时对航向误差的基础惩罚
            // double gain_q_yaw = 2400.0;     // 随曲率增加的航向误差惩罚增益

            // // // 1. 定义基础值和调节增益 (这些参数需要根据实际车辆进行精细调整)
            // // double base_q_xy = 200.0;     // 直线行驶时对位置误差的基础惩罚
            // // double gain_q_xy = 400.0;     // 随曲率增加的位置误差惩罚增益
            // // double base_q_yaw = 100.0;      // 直线行驶时对航向误差的基础惩罚
            // // double gain_q_yaw = 200.0;     // 随曲率增加的航向误差惩罚增益

            // double base_r_steer = 4.5;     // 直线行驶时对转向控制的基础惩罚
            // double gain_r_steer = 1000;       // 随曲率增加的转向控制惩罚削减量
            // double min_r_steer = 0.001;

            // // 1. 定义基础值和调节增益 (这些参数需要根据实际车辆进行精细调整)
            double base_q_xy = 150.0;     // 直线行驶时对位置误差的基础惩罚
            double gain_q_xy = 700.0;     // 随曲率增加的位置误差惩罚增益
            double base_q_yaw = 100.0;      // 直线行驶时对航向误差的基础惩罚
            double gain_q_yaw = 2400.0;     // 随曲率增加的航向误差惩罚增益

            // // 1. 定义基础值和调节增益 (这些参数需要根据实际车辆进行精细调整)
            // double base_q_xy = 200.0;     // 直线行驶时对位置误差的基础惩罚
            // double gain_q_xy = 400.0;     // 随曲率增加的位置误差惩罚增益
            // double base_q_yaw = 100.0;      // 直线行驶时对航向误差的基础惩罚
            // double gain_q_yaw = 200.0;     // 随曲率增加的航向误差惩罚增益

            double base_r_steer = 6;     // 直线行驶时对转向控制的基础惩罚
            double gain_r_steer = 1100;       // 随曲率增加的转向控制惩罚削减量
            const double min_r_steer = 2.0;  // Keep steering feedback bounded when the reference curvature grows.

            // // // 1. 定义基础值和调节增益 (这些参数需要根据实际车辆进行精细调整)
            // double base_q_xy = 200.0;     // 直线行驶时对位置误差的基础惩罚
            // double gain_q_xy = 500.0;     // 随曲率增加的位置误差惩罚增益
            // double base_q_yaw = 150.0;      // 直线行驶时对航向误差的基础惩罚
            // double gain_q_yaw = 2400.0;     // 随曲率增加的航向误差惩罚增益

            // // // 1. 定义基础值和调节增益 (这些参数需要根据实际车辆进行精细调整)
            // // double base_q_xy = 200.0;     // 直线行驶时对位置误差的基础惩罚
            // // double gain_q_xy = 400.0;     // 随曲率增加的位置误差惩罚增益
            // // double base_q_yaw = 100.0;      // 直线行驶时对航向误差的基础惩罚
            // // double gain_q_yaw = 200.0;     // 随曲率增加的航向误差惩罚增益

            // double base_r_steer = 4.5;     // 直线行驶时对转向控制的基础惩罚
            // double gain_r_steer = 3000;       // 随曲率增加的转向控制惩罚削减量
            // double min_r_steer = 0.001;

            // 2. 根据曲率的绝对值计算自适应的权重值
            // 曲率越大，对位置(x,y)和航向(yaw)的误差惩罚就越大
            double q_xy_val = base_q_xy + gain_q_xy * std::abs(k1);
            double q_yaw_val = base_q_yaw + gain_q_yaw * std::abs(k1);

            // 曲率越大，对转向控制的惩罚就越小，以允许更大胆的转向动作
            double r_steer_val = std::max(min_r_steer, base_r_steer - gain_r_steer * std::abs(k1));

            // 3. 使用计算出的值来设置Q和R矩阵
            MatrixXd Q(3,3);
            // Q矩阵对角线元素分别对应状态量X=[x_err, y_err, yaw_err]的惩罚
            Q << q_xy_val, 0, 0,
                0, q_xy_val, 0,
                0, 0, q_yaw_val;

            MatrixXd R(2,2);
            // R矩阵对角线元素分别对应控制量u=[v_correction, delta_correction]的惩罚
            R << 0.05, 0.0,          // 对速度变化的惩罚，暂时保持不变
                0.0, r_steer_val;   // 对转向角变化的自适应惩罚

            // --- 自适应逻辑结束 ---

            // geometry_msgs::msg::Pose current_ref_pose;
            // if(s0 < waypoints.size() - 10)
            // {
            //     current_ref_pose = waypoints[s0 + 10];
            // }
            // bool can_get_curvature = LQR_.stanleyControl(&kappa);//判断是否可以正常获取曲率
            // double ref_delta = atan2(current_ref_pose.position.y - LQR_.getCurrentPose().position.y, current_ref_pose.position.x - LQR_.getCurrentPose().position.x);
            // tf2::Quaternion quat_ref2;
            // tf2::fromMsg(LQR_.getCurrentPose().orientation, quat_ref2);
            // double roll_ref2, pitch_ref2, yaw_ref2;//定义存储roll,pitch and yaw的容器
            // tf2::Matrix3x3(quat_ref2).getRPY(roll_ref2, pitch_ref2, yaw_ref2); //进行转换
            // ref_delta = ref_delta - yaw_ref2;
            // MODIFICADO: 根据 velocity_source_ 参数选择目标速度
            double target_velocity = 0.0;
            if (velocity_source_ == 0) // 模式 0: 使用CSV文件中的速度
            {
                if (s0 >= 0 && s0 < waypoint_velocities_.size())
                {
                    target_velocity = waypoint_velocities_[static_cast<size_t>(s0)];
                }
            }
            else // 模式 1 (或其他值): 使用恒定速度
            {
                target_velocity = kmph2mps(const_velocity_);
            }
            
            LQR_.set_v_parameter(target_velocity); 
            LQR_.set_L_parameter(wheel_base_);

            double ref_delta = atan2(wheel_base_*k,1);
            const auto elapsed_time = now() - start_time;
            // cout << elapsed_time << endl;
            double dt_2 = elapsed_time.seconds();
            // cout << "************" << ref_delta << endl;
            // cout << "************" << ref_yaw << endl;
            vector<MatrixXd>state_space = ugv.stateSpace(ref_delta,ref_yaw,0.05,target_velocity,wheel_base_);
            geometry_msgs::msg::Pose current_pose = LQR_.getCurrentPose();
            // cout << state_space[0] << endl;
            // cout << state_space[1] << endl;
            // cout << Q << endl;
            // cout << R << endl;
            const double correction = LQR_.lqrControl(
                current_pose, waypoints, s0, state_space[0], state_space[1], Q, R);
            // Steering is converted to yaw rate through tan(delta).
            constexpr double max_steering_angle = 0.65;
            const double delta = std::clamp(ref_delta + correction, -max_steering_angle, max_steering_angle);
            publishTwistStamped(delta, s0, target_velocity);//重点：调用发布速度指令函数
            pub11_->publish(displayNextWaypoint(LQR_.getPoseOfNextWaypoint()));//调用发布下一个路径点可视化函数
            // pub13_.publish(displaySearchRadius(
            // stan_.getCurrentPose().position, stan_.getLookaheadDistance()));//调用发布搜索半径可视化函数
            // pub12_.publish(displayNextTarget(stan_.getPoseOfNextTarget()));//调用发布下一目标点可视化函数
            kappa = tan(delta) / wheel_base_;
            pub15_->publish(displayTrajectoryCircle(
                waypoint_follower::generateTrajectoryCircle(
                kappa, LQR_.getCurrentPose())));//调用发布轨迹圆可视化函数
            // if (add_virtual_end_waypoints_)//如果选择添加虚拟最终路径点
            // {
            // pub18_.publish(
            //     displayExpandWaypoints(stan_.getCurrentWaypoints(), expand_size_));//则调用发布扩展路径点可视化函数
            // }
            pub19_->publish(displayallWaypoints(waypoints));
            is_pose_set_ = false;
            is_velocity_set_ = false;
            //完成上述所有操作后将位姿、速度、路径点标志位置于false

            loop_rate.sleep();//程序挂起休眠一段时间，等待当前位姿、速度和路径点的更新
        }
    }
    // double StanleyNode::computeLookaheadDistance() const//定义计算前瞻量函数的具体实现
    // {
    //     if (velocity_source_ == enumToInteger(Mode::dialog))//若模式为手动模式，则采用固定前瞻量
    //     {
    //         return const_lookahead_distance_;
    //     }

    //     double maximum_lookahead_distance = current_linear_velocity_ * 10;
    //     double ld = current_linear_velocity_ * lookahead_distance_ratio_;//若采用路径点速度模式，则前瞻量由速度决定

    //     return ld < minimum_lookahead_distance_ ? minimum_lookahead_distance_ :
    //         ld > maximum_lookahead_distance ? maximum_lookahead_distance : ld;//判断式，保证前瞻量处于最大和最小前瞻量之间
    // }

    double LQRNode::computeCommandVelocity() const//定义计算命令速度的具体实现方式
    {
        if (velocity_source_ == enumToInteger(Mode::dialog))
        {
            return kmph2mps(const_velocity_);//当模式设定为手动时，速度设定为常数
        }

        return command_linear_velocity_;//当模式为路径点模式时，则返回路径点要求跟踪速度
    }

    void LQRNode::callbackFromCurrentPose(//定义订阅整车当前位姿的回调函数具体实现方式
    const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
    {
        static double last_time = 0;
        // cout << now().seconds() - last_time << endl;
        LQR_.setCurrentPose(msg);
        is_pose_set_ = true;
        last_time = now().seconds();
    }

    void LQRNode::publishTwistStamped(//发布速度指令函数
    double delta, double s0, double target_velocity) const
    {
        geometry_msgs::msg::TwistStamped ts;
        ts.header.stamp = now();
        // cout << delta << endl;
        ts.twist.linear.x = target_velocity;//判断能否获得曲率，若能则计算命令速度，若不能则将速度置为0
        ts.twist.angular.z = tan(delta) / wheel_base_ * ts.twist.linear.x;//判断能否获得曲率，若能则计算角速度，若不能则将角速度置为0
        // int current_index = LQR_.getIndexofNextWaypoint();
        int all_size = LQR_.getCurrentWaypoints().size() - 1;
        // cout << s0 << endl;
        // cout << all_size << endl;
        if(s0 == all_size)
        {
            ts.twist.linear.x = 0;
            ts.twist.angular.z = 0;
        }
        pub1_->publish(ts);//调用发布函数，将速度指令发布出去
    }



}
