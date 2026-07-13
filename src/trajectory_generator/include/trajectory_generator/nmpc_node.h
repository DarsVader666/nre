#ifndef TRAJECTORY_GENERATOR_NMPC_NODE_H
#define TRAJECTORY_GENERATOR_NMPC_NODE_H

#include <memory>
#include <optional>

#include <Eigen/Geometry>
#include <mavros_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "trajectory_generator/communication_module.h"
#include "trajectory_generator/model_predictive_control.h"
#include "trajectory_generator/xingying_receiver.h"

class NmpcNode : public rclcpp::Node
{
public:
    NmpcNode();

    void initialize();
    void setReferenceTrajectory(const ReferenceTrajectory &reference);
    bool controlStep();

private:
    bool capturePositionOrigin();
    void mavrosStateCallback(const mavros_msgs::msg::State &msg);
    Eigen::Vector3d currentEuler() const;

    XingyingReceiver xingying_;
    CommunicationModule communication_;
    std::shared_ptr<MPCController> mpc_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    std::optional<ReferenceTrajectory> mission_reference_;
    ReferenceTrajectory hold_reference_;

    bool connected_{false};
    bool armed_{false};
    bool offboard_{false};
    bool hold_ready_{false};
    bool position_origin_ready_{false};
    bool position_origin_pending_{false};
    Eigen::Vector3d position_origin_enu_{Eigen::Vector3d::Zero()};

    double control_rate_hz_;
    double hover_thrust_;
    double min_thrust_;
    double max_thrust_;
    double body_rate_limit_;
};

#endif  // TRAJECTORY_GENERATOR_NMPC_NODE_H
