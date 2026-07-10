#ifndef TRAJECTORY_GENERATOR_CONTROL_H
#define TRAJECTORY_GENERATOR_CONTROL_H

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>

// ROS2基础消息
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

// PX4消息（替代MAVROS）
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_rates_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/timesync_status.hpp>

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

    //PX4订阅回调
    void vehicle_status_cb(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
    void vehicle_local_position_cb(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
    void vehicle_attitude_cb(const px4_msgs::msg::VehicleAttitude::SharedPtr msg);
    void timesync_cb(const px4_msgs::msg::TimesyncStatus::SharedPtr msg);

    //命令发布
    void publish_offboard_control_mode();
    void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);
    void arm();
    void disarm();
    void engage_offboard_mode();

    // ROS2 订阅器
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr vehicle_attitude_sub_;
    rclcpp::Subscription<px4_msgs::msg::TimesyncStatus>::SharedPtr timesync_sub_;
    //rclcpp::Subscription<px4_msgs::msg::VehicleControlMode>::SharedPtr control_mode_sub_;
    // ROS2 发布器
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleRatesSetpoint>::SharedPtr vehicle_rates_setpoint_pub_;

    // 调试/可视化发布器
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr realpath_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr real_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr target_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr fcu_debug_pub_;

    //计算单个轨迹点
    bool getFuturePoint(double t_future, Eigen::Vector3d &pos, Eigen::Vector3d &vel, Eigen::Vector3d &acc) const;
    //填充参考轨迹
    void fillReferenceTrajectory(double time_elapsed, ReferenceTrajectory &ref_traj);

    // 状态变量
    bool armed_;
    bool offboard_mode_;
    uint64_t timestamp_;
    bool trajectory_ready_;

    Eigen::Vector3d current_pos_ENU_;
    Eigen::Vector3d current_pos_NED_;
    Eigen::Vector3d current_vel_NED_;
    Eigen::Vector3d current_vel_ENU_;
    Eigen::Vector3d current_euler_;
    tf2::Quaternion current_quat_NED_;

    nav_msgs::msg::Path plan_tra_;

    std::shared_ptr<MPCController> mpc_;
    std::shared_ptr<planner> planner_ptr_;
};









#endif // TRAJECTORY_GENERATOR_CONTROL_H