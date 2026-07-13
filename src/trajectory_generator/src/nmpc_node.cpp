#include "trajectory_generator/nmpc_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <mavros_msgs/msg/attitude_target.hpp>

NmpcNode::NmpcNode()
    : Node("nmpc_node"),
      xingying_(*this),
      communication_(*this),
      control_rate_hz_(declare_parameter<double>("control_rate_hz", 100.0)),
      hover_thrust_(declare_parameter<double>("hover_thrust", 0.728)),
      min_thrust_(declare_parameter<double>("min_thrust", 0.10)),
      max_thrust_(declare_parameter<double>("max_thrust", 1.0)),
      body_rate_limit_(declare_parameter<double>("body_rate_limit", 0.05))
{
    communication_.start(
        [this](const mavros_msgs::msg::State &msg) { mavrosStateCallback(msg); },
        {});
}

void NmpcNode::initialize()
{
    mpc_ = std::make_shared<MPCController>(shared_from_this());

    const double rate_hz = std::max(1.0, control_rate_hz_);
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / rate_hz));
    control_timer_ = create_wall_timer(period, [this]() { controlStep(); });
}

void NmpcNode::setReferenceTrajectory(const ReferenceTrajectory &reference)
{
    mission_reference_ = reference;
}

bool NmpcNode::controlStep()
{
    const XingyingState &state = xingying_.state();
    if (!mpc_ || !connected_ || !state.pose_received)
    {
        return false;
    }

    if (position_origin_pending_ && !capturePositionOrigin())
    {
        return false;
    }

    const Eigen::Vector3d control_position = position_origin_ready_
        ? state.position_enu - position_origin_enu_
        : state.position_enu;

    if (!hold_ready_)
    {
        for (int i = 0; i < hold_reference_.N; ++i)
        {
            hold_reference_.setPoint(
                i,
                control_position,
                Eigen::Vector3d::Zero(),
                Eigen::Vector3d::Zero());
        }
        hold_ready_ = true;
        RCLCPP_INFO(get_logger(), "Holding current position before OFFBOARD: [%.3f, %.3f, %.3f]",
                    control_position.x(), control_position.y(), control_position.z());
    }

    if (armed_ && offboard_ && mission_reference_)
    {
        mpc_->setReferenceTrajectory(*mission_reference_);
    }
    else
    {
        mpc_->setReferenceTrajectory(hold_reference_);
    }

    double thrust = 0.0;
    Eigen::Vector3d body_rate = Eigen::Vector3d::Zero();
    mpc_->computeControl(
        control_position,
        state.velocity_enu,
        currentEuler(),
        thrust,
        body_rate);

    mavros_msgs::msg::AttitudeTarget target;
    target.header.stamp = now();
    target.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;

    const double rate_limit = std::max(0.0, body_rate_limit_);
    target.body_rate.x = std::clamp(body_rate.x(), -rate_limit, rate_limit);
    target.body_rate.y = std::clamp(body_rate.y(), -rate_limit, rate_limit);
    target.body_rate.z = std::clamp(body_rate.z(), -rate_limit, rate_limit);

    const double hover_force = std::max(1e-6, mpc_->mass_ * mpc_->g_);
    const double normalized_thrust = thrust / hover_force * hover_thrust_;
    target.thrust = static_cast<float>(
        std::clamp(normalized_thrust, min_thrust_, max_thrust_));

    communication_.publishAttitudeTarget(target);
    return true;
}

bool NmpcNode::capturePositionOrigin()
{
    const XingyingState &state = xingying_.state();
    if (!state.pose_received)
    {
        return false;
    }

    position_origin_enu_ = state.position_enu;
    position_origin_ready_ = true;
    position_origin_pending_ = false;
    hold_ready_ = false;
    RCLCPP_INFO(get_logger(),
                "OFFBOARD origin captured from Xingying ENU: [%.3f, %.3f, %.3f]",
                position_origin_enu_.x(),
                position_origin_enu_.y(),
                position_origin_enu_.z());
    return true;
}

void NmpcNode::mavrosStateCallback(const mavros_msgs::msg::State &msg)
{
    const bool offboard_now = msg.mode == "OFFBOARD";
    if (offboard_now && !offboard_)
    {
        position_origin_pending_ = true;
        position_origin_ready_ = false;
        mission_reference_.reset();
        capturePositionOrigin();
    }

    connected_ = msg.connected;
    armed_ = msg.armed;
    offboard_ = offboard_now;
}

Eigen::Vector3d NmpcNode::currentEuler() const
{
    const Eigen::Quaterniond &q = xingying_.state().orientation_enu;
    const double sin_pitch = std::clamp(
        2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0);

    return Eigen::Vector3d(
        std::atan2(2.0 * (q.w() * q.x() + q.y() * q.z()),
                   1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y())),
        std::asin(sin_pitch),
        std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                   1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z())));
}
