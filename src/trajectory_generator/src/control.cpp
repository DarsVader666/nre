#include "trajectory_generator/control.h"

#include <algorithm>
#include <chrono>
#include <cmath>

// 构造control函数时，构建好所有的订阅者和发布者
control::control() : Node("offboard_control")
{
    use_xingying_ = this->declare_parameter<bool>("use_xingying", true);
    require_xingying_ = this->declare_parameter<bool>("require_xingying", true);
    xingying_pose_topic_ = this->declare_parameter<std::string>("xingying_pose_topic", "/vrpn_mocap/yeshouxianbei/pose");
    xingying_twist_topic_ = this->declare_parameter<std::string>("xingying_twist_topic", "/vrpn_mocap/yeshouxianbei/twist");
    xingying_timeout_s_ = std::max(0.05, this->declare_parameter<double>("xingying_timeout_s", 0.5));
    xingying_estimate_velocity_from_pose_ = this->declare_parameter<bool>("xingying_estimate_velocity_from_pose", true);
    mavros_state_topic_ = this->declare_parameter<std::string>("mavros_state_topic", "/mavros/state");
    mavros_local_odom_topic_ = this->declare_parameter<std::string>("mavros_local_odom_topic", "/mavros/local_position/odom");
    mavros_setpoint_topic_ = this->declare_parameter<std::string>("mavros_setpoint_topic", "/mavros/setpoint_raw/attitude");
    mavros_arm_service_ = this->declare_parameter<std::string>("mavros_arm_service", "/mavros/cmd/arming");
    mavros_hover_thrust_ = this->declare_parameter<double>("mavros_hover_thrust", 0.728);
    mavros_min_thrust_ = this->declare_parameter<double>("mavros_min_thrust", 0.10);
    mavros_max_thrust_ = this->declare_parameter<double>("mavros_max_thrust", 0.82);
    mavros_rate_limit_ = this->declare_parameter<double>("mavros_rate_limit", 0.05);
    mavros_body_rate_sign_x_ = this->declare_parameter<double>("mavros_body_rate_sign_x", 1.0);
    mavros_body_rate_sign_y_ = this->declare_parameter<double>("mavros_body_rate_sign_y", 1.0);
    mavros_body_rate_sign_z_ = this->declare_parameter<double>("mavros_body_rate_sign_z", 1.0);

    trajectory_ready_ = false;
    connected_ = false;
    armed_ = false;
    offboard_mode_ = false;
    local_odom_received_ = false;

    current_pos_ENU_.setZero();
    current_pos_NED_.setZero();
    current_vel_NED_.setZero();
    current_vel_ENU_.setZero();
    current_euler_.setZero();
    current_angular_vel_NED_.setZero();
    current_quat_NED_.setValue(0.0, 0.0, 0.0, 1.0);

    xingying_pose_received_ = false;
    xingying_twist_received_ = false;
    xingying_last_pose_valid_ = false;
    xingying_origin_W_ = Eigen::Vector3d(-1.471546, -1.211355, 0.159175);
    xingying_R_W_N_ << 0.0, 1.0, 0.0,
                       1.0, 0.0, 0.0,
                       0.0, 0.0, -1.0;

    xingying_R_calib_raw_ = quat_to_rot(0.772687, -0.045688, 0.591262, -0.226444);
    last_xingying_pos_NED_.setZero();
    const auto clock_type = this->get_clock()->get_clock_type();
    last_xingying_pose_time_ = rclcpp::Time(0, 0, clock_type);
    last_xingying_twist_time_ = rclcpp::Time(0, 0, clock_type);
    last_xingying_msg_stamp_ = rclcpp::Time(0, 0, clock_type);

    auto sensor_qos = rclcpp::SensorDataQoS();
    sensor_qos.keep_last(100);
    auto state_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();
    mavros_state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
        mavros_state_topic_, state_qos,
        std::bind(&control::mavros_state_cb, this, std::placeholders::_1));

    if (!use_xingying_)
    {
        local_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            mavros_local_odom_topic_, sensor_qos,
            std::bind(&control::local_odom_cb, this, std::placeholders::_1));
    }

    auto xingying_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    if (use_xingying_)
    {
        xingying_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            xingying_pose_topic_, xingying_qos,
            std::bind(&control::xingying_pose_cb, this, std::placeholders::_1));

        if (!xingying_twist_topic_.empty())
        {
            xingying_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
                xingying_twist_topic_, xingying_qos,
                std::bind(&control::xingying_twist_cb, this, std::placeholders::_1));
        }
    }

    attitude_target_pub_ = this->create_publisher<mavros_msgs::msg::AttitudeTarget>(
        mavros_setpoint_topic_, 20);
    arming_client_ = this->create_client<mavros_msgs::srv::CommandBool>(mavros_arm_service_);

    realpath_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/real_trajectory", 10);

    target_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/target_trajectory", 10);

    attitude_debug_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/uav_attitude", 10);

    real_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/real_vel", 10);

    target_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/target_vel", 10);

    thrust_debug_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
        "/nmpc/thrust", 10);

    nmpc_control_pub_ = this->create_publisher<mavros_msgs::msg::AttitudeTarget>(
        "/nmpc/control_input", 10);

    fcu_debug_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
        "/debug/fcu_status", 10);

    xingying_pose_ned_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/xingying/pose_ned", 10);

    xingying_vel_ned_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/xingying/vel_ned", 10);

    if (use_xingying_)
    {
        RCLCPP_INFO(this->get_logger(), "Control node initialized (strict Xingying state feedback)");
        RCLCPP_INFO(this->get_logger(), "Xingying pose: %s | twist: %s | timeout: %.2f s",
                    xingying_pose_topic_.c_str(),
                    xingying_twist_topic_.empty() ? "(disabled)" : xingying_twist_topic_.c_str(),
                    xingying_timeout_s_);
        RCLCPP_INFO(this->get_logger(), "MAVROS local odom feedback is disabled");
        RCLCPP_INFO(this->get_logger(), "Xingying fixed origin W: [%.6f, %.6f, %.6f]",
                    xingying_origin_W_(0), xingying_origin_W_(1), xingying_origin_W_(2));
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "Control node initialized (MAVROS odom mode)");
    }
}

// 初始化MPC控制器
void control::initialize()
{
    try
    {
        mpc_ = std::make_shared<MPCController>(shared_from_this());
        RCLCPP_INFO(this->get_logger(), "✓ NMPC controller created successfully");
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to create NMPC: %s", e.what());
        throw;
    }
}

void control::mavros_state_cb(const mavros_msgs::msg::State::SharedPtr msg)
{
    connected_ = msg->connected;
    armed_ = msg->armed;
    offboard_mode_ = (msg->mode == "OFFBOARD");

    static bool last_connected = false;
    static bool last_armed = false;
    static bool last_offboard = false;

    if (connected_ != last_connected || armed_ != last_armed || offboard_mode_ != last_offboard)
    {
        RCLCPP_INFO(this->get_logger(), "MAVROS | Connected: %s | OFFBOARD: %s | Armed: %s | Mode: %s",
                    connected_ ? "YES" : "NO",
                    offboard_mode_ ? "YES" : "NO",
                    armed_ ? "YES" : "NO",
                    msg->mode.c_str());
        last_connected = connected_;
        last_armed = armed_;
        last_offboard = offboard_mode_;
    }
}

void control::local_odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if (use_xingying_)
    {
        return;
    }

    current_pos_ENU_(0) = msg->pose.pose.position.x;
    current_pos_ENU_(1) = msg->pose.pose.position.y;
    current_pos_ENU_(2) = msg->pose.pose.position.z;
    current_vel_ENU_(0) = msg->twist.twist.linear.x;
    current_vel_ENU_(1) = msg->twist.twist.linear.y;
    current_vel_ENU_(2) = msg->twist.twist.linear.z;

    current_pos_NED_(0) = current_pos_ENU_(1);
    current_pos_NED_(1) = current_pos_ENU_(0);
    current_pos_NED_(2) = -current_pos_ENU_(2);
    current_vel_NED_(0) = current_vel_ENU_(1);
    current_vel_NED_(1) = current_vel_ENU_(0);
    current_vel_NED_(2) = -current_vel_ENU_(2);

    tf2::Quaternion q_enu_body(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Matrix3x3(q_enu_body).getRPY(current_euler_(0), current_euler_(1), current_euler_(2));

    local_odom_received_ = true;
}

Eigen::Matrix3d control::quat_to_rot(double x, double y, double z, double w) const
{
    Eigen::Quaterniond q(w, x, y, z);
    if (q.norm() < 1e-9)
    {
        return Eigen::Matrix3d::Identity();
    }
    q.normalize();
    return q.toRotationMatrix();
}

tf2::Quaternion control::rot_to_tf_quat(const Eigen::Matrix3d &R) const
{
    Eigen::Quaterniond q(R);
    q.normalize();
    return tf2::Quaternion(q.x(), q.y(), q.z(), q.w());
}

bool control::xingying_state_fresh()
{
    if (!use_xingying_ || !xingying_pose_received_)
    {
        return false;
    }

    return (this->get_clock()->now() - last_xingying_pose_time_).seconds() <= xingying_timeout_s_;
}

bool control::wait_for_xingying_state(const std::string &context)
{
    if (!use_xingying_ || !require_xingying_)
    {
        return true;
    }

    RCLCPP_INFO(this->get_logger(), "Waiting for fresh Xingying pose before %s...", context.c_str());

    rclcpp::Rate rate(20);
    int wait_count = 0;
    while (rclcpp::ok())
    {
        rclcpp::spin_some(shared_from_this());
        if (xingying_state_fresh())
        {
            publish_current_state_topics();
            RCLCPP_INFO(this->get_logger(), "✓ Fresh Xingying pose available; entering %s", context.c_str());
            return true;
        }

        rate.sleep();
        ++wait_count;

        if (wait_count % 20 == 0)
        {
            if (xingying_pose_received_)
            {
                const double age = (this->get_clock()->now() - last_xingying_pose_time_).seconds();
                RCLCPP_WARN(this->get_logger(), "Xingying pose is stale (age %.2f s); still waiting", age);
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "No Xingying pose received on %s; still waiting",
                            xingying_pose_topic_.c_str());
            }
        }
    }

    return false;
}

void control::xingying_pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    if (!use_xingying_)
    {
        return;
    }

    const Eigen::Vector3d pos_W(
        msg->pose.position.x,
        msg->pose.position.y,
        msg->pose.position.z);

    Eigen::Vector4d quat_xyzw(
        msg->pose.orientation.x,
        msg->pose.orientation.y,
        msg->pose.orientation.z,
        msg->pose.orientation.w);

    if (!pos_W.allFinite() || !quat_xyzw.allFinite() || quat_xyzw.norm() < 1e-9)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "Ignoring invalid Xingying pose sample");
        return;
    }
    quat_xyzw.normalize();

    const rclcpp::Time receive_time = this->get_clock()->now();
    rclcpp::Time msg_stamp(msg->header.stamp);
    if (msg_stamp.nanoseconds() == 0)
    {
        msg_stamp = receive_time;
    }

    const Eigen::Vector3d pos_ENU = pos_W - xingying_origin_W_;
    const Eigen::Matrix3d R_now_raw = quat_to_rot(quat_xyzw(0), quat_xyzw(1), quat_xyzw(2), quat_xyzw(3));
    const Eigen::Matrix3d R_Flu_Enu = R_now_raw * xingying_R_calib_raw_.transpose();
    const tf2::Quaternion quat_ENU = rot_to_tf_quat(R_Flu_Enu);
    tf2::Matrix3x3(quat_ENU).getRPY(current_euler_(0), current_euler_(1), current_euler_(2));

    // Legacy path kept for comparison:
    // const Eigen::Vector3d pos_NED = xingying_R_W_N_ * (pos_W - xingying_origin_W_);
    // const Eigen::Matrix3d R_F_N =
    //     xingying_R_W_N_ * R_now_raw * xingying_R_calib_raw_.transpose() * xingying_R_W_N_;
    // const tf2::Quaternion quat_NED = rot_to_tf_quat(R_F_N);

    bool can_use_derived_velocity = false;
    Eigen::Vector3d derived_vel_ENU = Eigen::Vector3d::Zero();
    if (xingying_last_pose_valid_)
    {
        const double dt = (msg_stamp - last_xingying_msg_stamp_).seconds();
        if (dt > 1e-4 && dt < 1.0)
        {
            derived_vel_ENU = (pos_ENU - last_xingying_pos_NED_) / dt;
            can_use_derived_velocity = true;
        }
    }

    current_pos_ENU_ = pos_ENU;
    xingying_pose_received_ = true;
    last_xingying_pose_time_ = receive_time;

    const bool twist_fresh = xingying_twist_received_ &&
                             ((receive_time - last_xingying_twist_time_).seconds() <= xingying_timeout_s_);
    if (xingying_estimate_velocity_from_pose_ && !twist_fresh && can_use_derived_velocity)
    {
        current_vel_ENU_ = derived_vel_ENU;
    }

    last_xingying_pos_NED_ = pos_ENU;
    last_xingying_msg_stamp_ = msg_stamp;
    xingying_last_pose_valid_ = true;

    geometry_msgs::msg::PoseStamped pose_enu;
    pose_enu.header = msg->header;
    pose_enu.header.stamp = msg_stamp;
    pose_enu.header.frame_id = "map";
    pose_enu.pose.position.x = pos_ENU(0);
    pose_enu.pose.position.y = pos_ENU(1);
    pose_enu.pose.position.z = pos_ENU(2);
    pose_enu.pose.orientation.x = quat_ENU.x();
    pose_enu.pose.orientation.y = quat_ENU.y();
    pose_enu.pose.orientation.z = quat_ENU.z();
    pose_enu.pose.orientation.w = quat_ENU.w();
    xingying_pose_ned_pub_->publish(pose_enu);

    publish_current_state_topics();
}

void control::xingying_twist_cb(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    if (!use_xingying_)
    {
        return;
    }

    const Eigen::Vector3d vel_W(
        msg->twist.linear.x,
        msg->twist.linear.y,
        msg->twist.linear.z);
    const Eigen::Vector3d angular_W(
        msg->twist.angular.x,
        msg->twist.angular.y,
        msg->twist.angular.z);

    if (!vel_W.allFinite() || !angular_W.allFinite())
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "Ignoring invalid Xingying twist sample");
        return;
    }

    current_vel_ENU_ = vel_W;
    current_angular_vel_NED_ = angular_W;
    xingying_twist_received_ = true;
    last_xingying_twist_time_ = this->get_clock()->now();

    geometry_msgs::msg::TwistStamped vel_enu;
    vel_enu.header = msg->header;
    if (vel_enu.header.stamp.sec == 0 && vel_enu.header.stamp.nanosec == 0)
    {
        vel_enu.header.stamp = this->get_clock()->now();
    }
    vel_enu.header.frame_id = "map";
    vel_enu.twist.linear.x = current_vel_ENU_(0);
    vel_enu.twist.linear.y = current_vel_ENU_(1);
    vel_enu.twist.linear.z = current_vel_ENU_(2);
    vel_enu.twist.angular.x = angular_W(0);
    vel_enu.twist.angular.y = angular_W(1);
    vel_enu.twist.angular.z = angular_W(2);
    xingying_vel_ned_pub_->publish(vel_enu);

    publish_current_state_topics();
}

bool control::arm(bool value)
{
    if (!arming_client_->wait_for_service(std::chrono::seconds(2)))
    {
        RCLCPP_ERROR(this->get_logger(), "MAVROS arming service unavailable: %s", mavros_arm_service_.c_str());
        return false;
    }

    auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    request->value = value;
    auto future = arming_client_->async_send_request(request);
    const auto ret = rclcpp::spin_until_future_complete(shared_from_this(), future, std::chrono::seconds(2));
    if (ret != rclcpp::FutureReturnCode::SUCCESS)
    {
        RCLCPP_ERROR(this->get_logger(), "Arming request timed out");
        return false;
    }

    const auto response = future.get();
    if (!response->success)
    {
        RCLCPP_ERROR(this->get_logger(), "%s request rejected by FCU", value ? "Arm" : "Disarm");
        return false;
    }

    RCLCPP_INFO(this->get_logger(), "%s request accepted by FCU", value ? "Arm" : "Disarm");
    return true;
}

void control::publish_attitude_target(double thrust, const Eigen::Vector3d &body_rate)
{
    mavros_msgs::msg::AttitudeTarget msg;
    msg.header.stamp = this->get_clock()->now();
    msg.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;

    const double hover_thrust_n = std::max(1e-3, mpc_->mass_ * mpc_->g_);
    const double thrust_ratio = (thrust / hover_thrust_n) * mavros_hover_thrust_;
    const double thrust_clamped = std::clamp(thrust_ratio, mavros_min_thrust_, mavros_max_thrust_);
    const double rate_limit = std::max(0.05, mavros_rate_limit_);

    msg.body_rate.x = std::clamp(mavros_body_rate_sign_x_ * body_rate(0), -rate_limit, rate_limit);
    msg.body_rate.y = std::clamp(mavros_body_rate_sign_y_ * body_rate(1), -rate_limit, rate_limit);
    msg.body_rate.z = std::clamp(mavros_body_rate_sign_z_ * body_rate(2), -rate_limit, rate_limit);
    msg.thrust = static_cast<float>(thrust_clamped);

    attitude_target_pub_->publish(msg);
    publish_nmpc_debug(thrust, thrust_ratio, thrust_clamped, msg);
}

void control::publish_nmpc_debug(double thrust,
                                 double thrust_ratio,
                                 double thrust_clamped,
                                 const mavros_msgs::msg::AttitudeTarget &attitude_target)
{
    if (nmpc_control_pub_)
    {
        nmpc_control_pub_->publish(attitude_target);
    }

    if (thrust_debug_pub_)
    {
        geometry_msgs::msg::PointStamped thrust_msg;
        thrust_msg.header = attitude_target.header;
        thrust_msg.header.frame_id = "nmpc";
        thrust_msg.point.x = thrust;           // raw NMPC thrust in N
        thrust_msg.point.y = thrust_ratio;     // normalized thrust before clamp
        thrust_msg.point.z = thrust_clamped;   // normalized thrust sent to MAVROS
        thrust_debug_pub_->publish(thrust_msg);
    }
}

// 存以下planner指针方便后续调用求解器
void control::setPlanner(std::shared_ptr<planner> planner_ptr)
{
    planner_ptr_ = planner_ptr;
}

// 将规划器生成的离散轨迹点序列保存到控制器中，并标记轨迹已经准备就绪
void control::setTrajectory(const nav_msgs::msg::Path &traj)
{
    plan_tra_ = traj;
    trajectory_ready_ = true;
}

// 等待连接
bool control::waitForConnection()
{
    rclcpp::Rate rate(20);
    int wait_count = 0;

    RCLCPP_INFO(this->get_logger(), "Waiting for MAVROS FCU connection...");

    while (rclcpp::ok() && !connected_)
    {
        rclcpp::spin_some(shared_from_this());
        rate.sleep();

        if (++wait_count % 100 == 0)
        {
            RCLCPP_WARN(this->get_logger(), "Still waiting... (%d s)", wait_count / 20);
        }
    }

    RCLCPP_INFO(this->get_logger(), "✓ MAVROS connected to FCU");
    return connected_;
}

// 切换板外+解锁，准备进入控制主循环
bool control::setOffboardAndArm()
{
    rclcpp::Rate rate(100);
    if (!wait_for_xingying_state("OFFBOARD arming sequence"))
    {
        return false;
    }

    RCLCPP_INFO(this->get_logger(), "Starting OFFBOARD warmup; arm and mode switch are expected from RC");

    for (int i = 0; i < 100; i++)
    {
        rclcpp::spin_some(shared_from_this());
        if (require_xingying_ && !xingying_state_fresh())
        {
            RCLCPP_ERROR(this->get_logger(), "Xingying pose lost during OFFBOARD warmup; refusing to arm");
            return false;
        }
        publish_attitude_target(mpc_ ? (mpc_->mass_ * mpc_->g_) : 9.81, Eigen::Vector3d::Zero());

        rate.sleep();
    }

    int wait_count = 0;

    while (rclcpp::ok())
    {
        rclcpp::spin_some(shared_from_this());
        if (require_xingying_ && !xingying_state_fresh())
        {
            RCLCPP_ERROR(this->get_logger(), "Xingying pose lost before arm/offboard; refusing to continue");
            return false;
        }

        publish_attitude_target(mpc_ ? (mpc_->mass_ * mpc_->g_) : 9.81, Eigen::Vector3d::Zero());

        if (armed_ && offboard_mode_)
        {
            RCLCPP_INFO(this->get_logger(), "✓ Armed and OFFBOARD active. Starting NMPC.");
            rclcpp::sleep_for(std::chrono::seconds(1)); // 板外和解锁后等待1s进入控制循环
            return true;
        }

        ++wait_count;
        if (wait_count % 100 == 0)
        {
            if (!armed_)
            {
                RCLCPP_WARN(this->get_logger(), "Still waiting for RC arm...");
            }
            else if (!offboard_mode_)
            {
                RCLCPP_WARN(this->get_logger(), "Armed. Waiting for RC to switch OFFBOARD...");
            }
        }

        rate.sleep();
    }

    return false;
}

// 坐标系转换
void control::NED_to_ENU()
{
    if (!use_xingying_ && local_odom_received_)
    {
        return;
    }

    // 位置转换：ENU的X = NED的Y，ENU的Y = NED的X，ENU的Z = -NED的Z
    current_pos_ENU_(0) = current_pos_NED_(1);  // Y_NED -> X_ENU
    current_pos_ENU_(1) = current_pos_NED_(0);  // X_NED -> Y_ENU
    current_pos_ENU_(2) = -current_pos_NED_(2); // Z_NED -> -Z_ENU

    // 速度转换：同理
    current_vel_ENU_(0) = current_vel_NED_(1);  // vy_NED -> vx_ENU
    current_vel_ENU_(1) = current_vel_NED_(0);  // vx_NED -> vy_ENU
    current_vel_ENU_(2) = -current_vel_NED_(2); // vz_NED -> -vz_ENU

    // 1. NED → ENU 的旋转四元数
    tf2::Quaternion q_rotate_z;
    q_rotate_z.setRPY(0, 0, -M_PI / 2); // 绕 Z 转 -90°
    tf2::Quaternion q_rotate_x;
    q_rotate_x.setRPY(M_PI, 0, 0); // 绕 X 转 180°
    tf2::Quaternion q_NED_to_ENU = q_rotate_x * q_rotate_z;

    // 2. FRD → FLU 旋转（绕 X 转 180°）
    tf2::Quaternion q_FRD_to_FLU(1, 0, 0, 0); // tf2 顺序 (x,y,z,w)

    // 3. 将 NED 下的姿态四元数（从机体 FRD 到 NED）转换为 ENU 下的姿态四元数（从机体 FLU 到 ENU）
    tf2::Quaternion q_ENU_body = q_NED_to_ENU * current_quat_NED_ * q_FRD_to_FLU;

    // 4. 提取欧拉角（ENU/FLU 下）
    tf2::Matrix3x3 m(q_ENU_body);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_euler_(0) = roll;
    current_euler_(1) = pitch;
    current_euler_(2) = yaw;
}

void control::publish_current_state_topics()
{
    geometry_msgs::msg::PoseStamped real_pose;
    real_pose.header.frame_id = "map";
    real_pose.header.stamp = this->get_clock()->now();
    real_pose.pose.position.x = current_pos_ENU_(0);
    real_pose.pose.position.y = current_pos_ENU_(1);
    real_pose.pose.position.z = current_pos_ENU_(2);

    tf2::Quaternion q;
    q.setRPY(current_euler_(0), current_euler_(1), current_euler_(2));
    real_pose.pose.orientation.x = q.x();
    real_pose.pose.orientation.y = q.y();
    real_pose.pose.orientation.z = q.z();
    real_pose.pose.orientation.w = q.w();
    realpath_pub_->publish(real_pose);
    attitude_debug_pub_->publish(real_pose);

    geometry_msgs::msg::TwistStamped real_vel;
    real_vel.header.frame_id = "map";
    real_vel.header.stamp = real_pose.header.stamp;
    real_vel.twist.linear.x = current_vel_ENU_(0);
    real_vel.twist.linear.y = current_vel_ENU_(1);
    real_vel.twist.linear.z = current_vel_ENU_(2);
    real_vel_pub_->publish(real_vel);
}

// 单个轨迹点计算实现
bool control::getFuturePoint(double t_future,
                             Eigen::Vector3d &pos,
                             Eigen::Vector3d &vel,
                             Eigen::Vector3d &acc) const
{
    double accumulated_time = 0.0;
    int segment = -1;
    double local_time = 0.0;

    for (Eigen::Index j = 0; j < planner_ptr_->time.size(); ++j)
    {
        if (t_future <= accumulated_time + planner_ptr_->time(j))
        {
            segment = static_cast<int>(j);
            local_time = t_future - accumulated_time;
            break;
        }
        accumulated_time += planner_ptr_->time(j);
    }

    if (segment == -1)
    {
        segment = planner_ptr_->time.size() - 1;
        local_time = planner_ptr_->time(segment);
    }

    pos = planner_ptr_->getPosPoly(planner_ptr_->poly_coeff, segment, local_time);
    vel = planner_ptr_->getVelPoly(planner_ptr_->poly_coeff, segment, local_time);
    // std::cout<<"pos: "<<pos.transpose()<<" | vel: "<<vel.transpose()<<std::endl;
    acc = planner_ptr_->getAccPoly(planner_ptr_->poly_coeff, segment, local_time);

    return true;
}

// 填充参考轨迹
void control::fillReferenceTrajectory(double time_elapsed, ReferenceTrajectory &ref_traj)
{
    const double dt = 0.04; // 与创建 ref_traj 时一致
    const int N = 20;
    const double max_acc = 5.0;

    for (int i = 0; i < N; ++i)
    {
        double t_future = time_elapsed + i * dt;
        Eigen::Vector3d pos, vel, acc;
        getFuturePoint(t_future, pos, vel, acc);
        // 如需恢复“锁定当前位置 x/y，只让 z 变化”的测试模式，可使用下面这组覆盖逻辑。
        // const double hold_x_enu = current_pos_ENU_(0);
        // const double hold_y_enu = current_pos_ENU_(1);
        // pos(0) = hold_x_enu;
        // pos(1) = hold_y_enu;
        // vel(0) = 0.0;
        // vel(1) = 0.0;
        // acc(0) = 0.0;
        // acc(1) = 0.0;

        // 限幅加速度
        acc(0) = std::clamp(acc(0), -max_acc, max_acc);
        acc(1) = std::clamp(acc(1), -max_acc, max_acc);
        acc(2) = std::clamp(acc(2), -max_acc, max_acc);

        ref_traj.setPoint(i, pos, vel, acc); // 把计算得到的20个轨迹点依次压进去
        if (i == 0)
        {
            // 发布第一个点作为当前目标，没啥用，现在不用RVIZ了
            geometry_msgs::msg::PoseStamped target_msg;
            target_msg.header.frame_id = "map";
            target_msg.header.stamp = this->get_clock()->now();
            target_msg.pose.position.x = pos(0);
            target_msg.pose.position.y = pos(1);
            target_msg.pose.position.z = pos(2);
            target_msg.pose.orientation.w = 1.0;
            target_pub_->publish(target_msg);
            geometry_msgs::msg::PoseStamped target_pose;
            target_pose.header.frame_id = "map";
            target_pose.header.stamp = this->get_clock()->now();
            target_pose.pose.position.x = pos(0);
            target_pose.pose.position.y = pos(1);
            target_pose.pose.position.z = pos(2);
            target_pose.pose.orientation.w = 1.0; // 目标姿态暂设为水平
            target_pub_->publish(target_pose);

            // 2. 发布目标速度
            geometry_msgs::msg::TwistStamped target_vel;
            target_vel.header.frame_id = "map";
            target_vel.header.stamp = this->get_clock()->now();
            target_vel.twist.linear.x = vel(0);
            target_vel.twist.linear.y = vel(1);
            target_vel.twist.linear.z = vel(2);
        }
    }
}

void control::px4_follow_nmpc()
{
    if (!trajectory_ready_ || plan_tra_.poses.empty()) // 检验轨迹是否准备好
    {
        RCLCPP_ERROR(this->get_logger(), "Trajectory not ready!");
        return;
    }

    if (!mpc_) // 检验MPC是否初始化
    {
        RCLCPP_ERROR(this->get_logger(), "NMPC not initialized!");
        return;
    }

    // 检验planner指针是否存在，闭式求解器是否能用
    if (!planner_ptr_ || planner_ptr_->poly_coeff.rows() == 0)

    {
        RCLCPP_ERROR(this->get_logger(), "Planner not set!");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "========================================");
    RCLCPP_INFO(this->get_logger(), "Starting NMPC Trajectory Following");

    double total_time = planner_ptr_->time.sum();
    RCLCPP_INFO(this->get_logger(), "Total time: %.2f s", total_time);
    RCLCPP_INFO(this->get_logger(), "========================================");

    rclcpp::sleep_for(std::chrono::milliseconds(500));

    rclcpp::Time trajectory_start = this->get_clock()->now(); // 记录开始时间
    rclcpp::Rate rate(100);
    ReferenceTrajectory ref_traj(20, 0.04); // 20步，步长0.04s
    int loop_count = 0;

    while (rclcpp::ok())
    {
        rclcpp::spin_some(shared_from_this());
        if (require_xingying_ && !xingying_state_fresh())
        {
            RCLCPP_ERROR(this->get_logger(), "Xingying pose lost during NMPC tracking; stopping setpoints");
            return;
        }

        double time_elapsed = (this->get_clock()->now() - trajectory_start).seconds();
        if (time_elapsed >= total_time)
        {
            RCLCPP_INFO(this->get_logger(), "✓ Trajectory completed!");
            break;
        }

        publish_current_state_topics();

        // 填充未来20组轨迹点
        fillReferenceTrajectory(time_elapsed, ref_traj);

        // 调用NMPC
        mpc_->setReferenceTrajectory(ref_traj); // 把参考轨迹传给MPC控制器，MPC内部会把这些点压到acados的输入里去
        double thrust;
        Eigen::Vector3d angular_vel;
        try
        {
            mpc_->computeControl(
                current_pos_ENU_, current_vel_ENU_, current_euler_,
                thrust, angular_vel);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "NMPC failed: %s", e.what());
            thrust = mpc_->mass_ * mpc_->g_;
            angular_vel = Eigen::Vector3d::Zero();
        }

        geometry_msgs::msg::TwistStamped target_vel_debug;
        target_vel_debug.header.stamp = this->get_clock()->now();
        target_vel_debug.header.frame_id = "map";

        // 填充目标线速度 (来自参考轨迹第0个点)
        const auto &ref_now = ref_traj.getPoint(0);
        target_vel_debug.twist.linear.x = ref_now.velocity(0);
        target_vel_debug.twist.linear.y = ref_now.velocity(1);
        target_vel_debug.twist.linear.z = ref_now.velocity(2);

        // 填充目标角速度 (来自 MPC 刚刚算出的结果)
        target_vel_debug.twist.angular.x = angular_vel(0);
        target_vel_debug.twist.angular.y = angular_vel(1);
        target_vel_debug.twist.angular.z = angular_vel(2);

        target_vel_pub_->publish(target_vel_debug);
        publish_attitude_target(thrust, angular_vel);

        if (loop_count % 10 == 0)
        {
            const TrajectoryPoint &ref_now = ref_traj.getPoint(0);
            Eigen::Vector3d pos_error = ref_now.position - current_pos_ENU_;
            RCLCPP_INFO(this->get_logger(), "thrust calculated: %.3f | pos error: [%.2f, %.2f, %.2f]", thrust, pos_error(0), pos_error(1), pos_error(2));
            RCLCPP_INFO(this->get_logger(), "angular velocity: [%.2f, %.2f, %.2f]", angular_vel(0), angular_vel(1), angular_vel(2));
        }

        loop_count++;
        rate.sleep();
    }

    RCLCPP_INFO(this->get_logger(), "✓ Mission completed!");

    // 悬停2秒
    for (int i = 0; i < 200; i++)
    {
        rclcpp::spin_some(shared_from_this());
        if (require_xingying_ && !xingying_state_fresh())
        {
            RCLCPP_ERROR(this->get_logger(), "Xingying pose lost during final hover; stopping setpoints");
            return;
        }

        publish_attitude_target(mpc_->mass_ * mpc_->g_, Eigen::Vector3d::Zero());
        rate.sleep();
    }
}
