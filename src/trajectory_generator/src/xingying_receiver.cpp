#include "trajectory_generator/xingying_receiver.h"

#include <functional>
#include <string>

XingyingReceiver::XingyingReceiver(rclcpp::Node &node)
{
    const auto pose_topic = node.declare_parameter<std::string>(
        "xingying_pose_topic", "/vrpn_mocap/yeshouxianbei/pose");
    const auto twist_topic = node.declare_parameter<std::string>(
        "xingying_twist_topic", "/vrpn_mocap/yeshouxianbei/twist");
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).best_effort();

    pose_sub_ = node.create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic, qos,
        std::bind(&XingyingReceiver::poseCallback, this, std::placeholders::_1));
    twist_sub_ = node.create_subscription<geometry_msgs::msg::TwistStamped>(
        twist_topic, qos,
        std::bind(&XingyingReceiver::twistCallback, this, std::placeholders::_1));
}

void XingyingReceiver::poseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    const Eigen::Vector3d position(
        msg->pose.position.x,
        msg->pose.position.y,
        msg->pose.position.z);
    const Eigen::Quaterniond orientation(
        msg->pose.orientation.w,
        msg->pose.orientation.x,
        msg->pose.orientation.y,
        msg->pose.orientation.z);

    state_.pose_received = transform_.xingyingPoseToEnu(
        position,
        orientation,
        state_.position_enu,
        state_.orientation_enu);
}

void XingyingReceiver::twistCallback(
    const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    const Eigen::Vector3d velocity(
        msg->twist.linear.x,
        msg->twist.linear.y,
        msg->twist.linear.z);
    const Eigen::Vector3d angular_velocity(
        msg->twist.angular.x,
        msg->twist.angular.y,
        msg->twist.angular.z);

    if (velocity.allFinite() && angular_velocity.allFinite())
    {
        state_.velocity_enu = transform_.xingyingVectorToEnu(velocity);
        state_.angular_velocity_enu = transform_.xingyingVectorToEnu(angular_velocity);
        state_.twist_received = true;
    }
}

const XingyingState &XingyingReceiver::state() const
{
    return state_;
}
