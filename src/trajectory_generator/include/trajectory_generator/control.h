#ifndef TRAJECTORY_GENERATOR_CONTROL_H
#define TRAJECTORY_GENERATOR_CONTROL_H

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include <string>

// ROS2基础消息
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

// 本地头文件
#include "trajectory_generator/model_predictive_control.h"
#include "trajectory_generator/planner.h"

class control : public rclcpp::Node{
public:
    //发布者
    control();
    ~control()=default;

    void initialize();//初始化函数
    void setPlanner(std::shared_ptr<planner> planner_ptr);
    void setTrajectory(const nav_msgs::msg::Path &traj);

    bool waitForConnection();
    bool setOffboardAndArm();
    void px4_follow_nmpc();//主控

private:
    //坐标转换
    void NED_to_ENU();

    void mavros_state_cb(const mavros_msgs::msg::State::SharedPtr msg);
    void local_odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg);
    void xingying_pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void xingying_twist_cb(const geometry_msgs::msg::TwistStamped::SharedPtr msg);

    bool arm(bool value);
    void publish_attitude_target(double thrust, const Eigen::Vector3d &body_rate);
    void publish_current_state_topics();
    void publish_nmpc_debug(double thrust,
                            double thrust_ratio,
                            double thrust_clamped,
                            const mavros_msgs::msg::AttitudeTarget &attitude_target);
    bool wait_for_xingying_state(const std::string &context);

    // 星影坐标转换
    Eigen::Matrix3d quat_to_rot(double x, double y, double z, double w) const;
    tf2::Quaternion rot_to_tf_quat(const Eigen::Matrix3d &R) const;
    bool xingying_state_fresh();

    // ROS2 订阅器
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr mavros_state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr local_odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr xingying_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr xingying_twist_sub_;
    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude_target_pub_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;

    // 调试/可视化发布器
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr realpath_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr attitude_debug_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr real_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr target_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr thrust_debug_pub_;
    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr nmpc_control_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr fcu_debug_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr xingying_pose_ned_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr xingying_vel_ned_pub_;

    //计算单个轨迹点
    bool getFuturePoint(double t_future, Eigen::Vector3d &pos, Eigen::Vector3d &vel, Eigen::Vector3d &acc) const;
    //填充参考轨迹
    void fillReferenceTrajectory(double time_elapsed, ReferenceTrajectory &ref_traj);

    // 状态变量
    bool connected_;
    bool armed_;
    bool offboard_mode_;
    bool trajectory_ready_;
    bool local_odom_received_;

    Eigen::Vector3d current_pos_ENU_;
    Eigen::Vector3d current_pos_NED_;
    Eigen::Vector3d current_vel_NED_;
    Eigen::Vector3d current_vel_ENU_;
    Eigen::Vector3d current_euler_;
    Eigen::Vector3d current_angular_vel_NED_;
    tf2::Quaternion current_quat_NED_;

    bool use_xingying_;
    bool require_xingying_;
    bool xingying_pose_received_;
    bool xingying_twist_received_;
    bool xingying_last_pose_valid_;
    bool xingying_estimate_velocity_from_pose_;
    double xingying_timeout_s_;
    double mavros_hover_thrust_;
    double mavros_min_thrust_;
    double mavros_max_thrust_;
    double mavros_rate_limit_;
    double mavros_body_rate_sign_x_;
    double mavros_body_rate_sign_y_;
    double mavros_body_rate_sign_z_;
    std::string xingying_pose_topic_;
    std::string xingying_twist_topic_;
    std::string mavros_state_topic_;
    std::string mavros_local_odom_topic_;
    std::string mavros_setpoint_topic_;
    std::string mavros_arm_service_;
    rclcpp::Time last_xingying_pose_time_;
    rclcpp::Time last_xingying_twist_time_;
    rclcpp::Time last_xingying_msg_stamp_;
    Eigen::Vector3d last_xingying_pos_NED_;
    Eigen::Vector3d xingying_origin_W_;
    Eigen::Matrix3d xingying_R_W_N_;
    Eigen::Matrix3d xingying_R_calib_raw_;

    nav_msgs::msg::Path plan_tra_;

    std::shared_ptr<MPCController> mpc_;
    std::shared_ptr<planner> planner_ptr_;
};









#endif // TRAJECTORY_GENERATOR_CONTROL_H
