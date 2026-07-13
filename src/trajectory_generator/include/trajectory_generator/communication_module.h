#ifndef TRAJECTORY_GENERATOR_COMMUNICATION_MODULE_H
#define TRAJECTORY_GENERATOR_COMMUNICATION_MODULE_H

#include <functional>
#include <string>

#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

struct CommunicationTopics
{
    std::string mavros_state{"/mavros/state"};
    std::string mavros_local_odometry{"/mavros/local_position/odom"};
    std::string mavros_attitude_setpoint{"/mavros/setpoint_raw/attitude"};
    std::string mavros_arm_service{"/mavros/cmd/arming"};
};

// ROS 2/MAVROS transport only. Coordinate math and state integration stay outside.
class CommunicationModule
{
public:
    using StateCallback = std::function<void(const mavros_msgs::msg::State &)>;
    using OdometryCallback = std::function<void(const nav_msgs::msg::Odometry &)>;
    using ArmResultCallback = std::function<void(bool)>;

    CommunicationModule(rclcpp::Node &node,
                        CommunicationTopics topics = CommunicationTopics());

    void start(StateCallback state_callback,
               OdometryCallback odometry_callback);

    void publishAttitudeTarget(const mavros_msgs::msg::AttitudeTarget &target);
    bool requestArm(bool arm, ArmResultCallback result_callback = {});

private:
    rclcpp::Node &node_;
    CommunicationTopics topics_;

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude_target_pub_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
};

#endif  // TRAJECTORY_GENERATOR_COMMUNICATION_MODULE_H
