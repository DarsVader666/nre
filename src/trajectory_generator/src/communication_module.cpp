#include "trajectory_generator/communication_module.h"

#include <chrono>
#include <utility>

CommunicationModule::CommunicationModule(rclcpp::Node &node, CommunicationTopics topics)
    : node_(node), topics_(std::move(topics))
{
}

void CommunicationModule::start(StateCallback state_callback,
                                OdometryCallback odometry_callback)
{
    const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();
    auto sensor_qos = rclcpp::SensorDataQoS();
    sensor_qos.keep_last(100);

    state_sub_ = node_.create_subscription<mavros_msgs::msg::State>(
        topics_.mavros_state, state_qos,
        [callback = std::move(state_callback)](mavros_msgs::msg::State::SharedPtr msg) {
            if (callback) callback(*msg);
        });

    odometry_sub_ = node_.create_subscription<nav_msgs::msg::Odometry>(
        topics_.mavros_local_odometry, sensor_qos,
        [callback = std::move(odometry_callback)](nav_msgs::msg::Odometry::SharedPtr msg) {
            if (callback) callback(*msg);
        });

    attitude_target_pub_ = node_.create_publisher<mavros_msgs::msg::AttitudeTarget>(
        topics_.mavros_attitude_setpoint, 20);
    arm_client_ = node_.create_client<mavros_msgs::srv::CommandBool>(topics_.mavros_arm_service);
}

void CommunicationModule::publishAttitudeTarget(
    const mavros_msgs::msg::AttitudeTarget &target)
{
    if (attitude_target_pub_)
    {
        attitude_target_pub_->publish(target);
    }
}

bool CommunicationModule::requestArm(bool arm, ArmResultCallback result_callback)
{
    if (!arm_client_ || !arm_client_->wait_for_service(std::chrono::seconds(2)))
    {
        return false;
    }

    auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    request->value = arm;
    arm_client_->async_send_request(
        request,
        [callback = std::move(result_callback)](
            rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
            if (callback) callback(future.get()->success);
        });
    return true;
}
