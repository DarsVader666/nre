#ifndef TRAJECTORY_GENERATOR_COMMUNICATION_MODULE_H
#define TRAJECTORY_GENERATOR_COMMUNICATION_MODULE_H

#include <functional>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace trajectory_generator
{

struct CommunicationTopics
{
    std::string mavros_state{"/mavros/state"};
    std::string mavros_local_odometry{"/mavros/local_position/odom"};
    std::string mavros_attitude_setpoint{"/mavros/setpoint_raw/attitude"};
    std::string mavros_arm_service{"/mavros/cmd/arming"};
    std::string xingying_pose{"/vrpn_mocap/yeshouxianbei/pose"};
    std::string xingying_twist{"/vrpn_mocap/yeshouxianbei/twist"};
};

// ROS 2/MAVROS transport only. Coordinate math and state integration stay outside.
class CommunicationModule
{
public:
    using StateCallback = std::function<void(const mavros_msgs::msg::State &)>;
    using OdometryCallback = std::function<void(const nav_msgs::msg::Odometry &)>;
    using PoseCallback = std::function<void(const geometry_msgs::msg::PoseStamped &)>;
    using TwistCallback = std::function<void(const geometry_msgs::msg::TwistStamped &)>;
    using ArmResultCallback = std::function<void(bool)>;

    CommunicationModule(rclcpp::Node::SharedPtr node,
                        CommunicationTopics topics = CommunicationTopics());

    void start(StateCallback state_callback,
               OdometryCallback odometry_callback,
               PoseCallback pose_callback,
               TwistCallback twist_callback);

    void publishAttitudeTarget(const mavros_msgs::msg::AttitudeTarget &target);
    bool requestArm(bool arm, ArmResultCallback result_callback = {});

private:
    rclcpp::Node::SharedPtr node_;
    CommunicationTopics topics_;

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude_target_pub_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
};

}  // namespace trajectory_generator

#endif  // TRAJECTORY_GENERATOR_COMMUNICATION_MODULE_H
