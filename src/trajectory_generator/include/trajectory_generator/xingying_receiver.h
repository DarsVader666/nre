#ifndef TRAJECTORY_GENERATOR_XINGYING_RECEIVER_H
#define TRAJECTORY_GENERATOR_XINGYING_RECEIVER_H

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "trajectory_generator/coordinate_transform.h"

struct XingyingState
{
    Eigen::Vector3d position_enu{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity_enu{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity_enu{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation_enu{Eigen::Quaterniond::Identity()};
    bool pose_received{false};
    bool twist_received{false};
};

class XingyingReceiver
{
public:
    explicit XingyingReceiver(rclcpp::Node &node);

    const XingyingState &state() const;

private:
    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void twistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);

    CoordinateTransform transform_;
    XingyingState state_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
};

#endif  // TRAJECTORY_GENERATOR_XINGYING_RECEIVER_H
