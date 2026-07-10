#include "trajectory_generator/data_integrator.h"

#include <algorithm>

namespace trajectory_generator
{

namespace
{
constexpr double kNanosecondsPerSecond = 1.0e9;
}

DataIntegrator::DataIntegrator(CoordinateTransform transform,
                               double timeout_s,
                               bool estimate_velocity_from_pose)
    : transform_(std::move(transform)),
      timeout_s_(std::max(0.05, timeout_s)),
      estimate_velocity_from_pose_(estimate_velocity_from_pose)
{
}

bool DataIntegrator::updateXingyingPose(const geometry_msgs::msg::PoseStamped &msg,
                                        std::int64_t receive_time_ns)
{
    const Eigen::Vector3d position_w(
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
    const Eigen::Quaterniond orientation_raw(
        msg.pose.orientation.w,
        msg.pose.orientation.x,
        msg.pose.orientation.y,
        msg.pose.orientation.z);

    Eigen::Vector3d position_enu;
    Eigen::Quaterniond orientation_enu;
    if (!transform_.xingyingPoseToEnu(
            position_w, orientation_raw, position_enu, orientation_enu))
    {
        return false;
    }

    std::int64_t sample_stamp_ns = stampToNanoseconds(msg.header.stamp);
    if (sample_stamp_ns == 0)
    {
        sample_stamp_ns = receive_time_ns;
    }

    const bool twist_fresh = state_.twist_received &&
        (receive_time_ns - last_twist_receive_ns_) / kNanosecondsPerSecond <= timeout_s_;

    if (estimate_velocity_from_pose_ && !twist_fresh && last_pose_valid_)
    {
        const double dt = (sample_stamp_ns - last_pose_stamp_ns_) / kNanosecondsPerSecond;
        if (dt > 1e-4 && dt < 1.0)
        {
            state_.velocity_enu = (position_enu - last_position_enu_) / dt;
        }
    }

    state_.position_enu = position_enu;
    state_.orientation_enu = orientation_enu;
    state_.pose_received = true;

    last_position_enu_ = position_enu;
    last_pose_stamp_ns_ = sample_stamp_ns;
    last_pose_receive_ns_ = receive_time_ns;
    last_pose_valid_ = true;
    return true;
}

bool DataIntegrator::updateXingyingTwist(const geometry_msgs::msg::TwistStamped &msg,
                                         std::int64_t receive_time_ns)
{
    const Eigen::Vector3d linear_w(
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z);
    const Eigen::Vector3d angular_w(
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z);

    if (!linear_w.allFinite() || !angular_w.allFinite())
    {
        return false;
    }

    state_.velocity_enu = transform_.xingyingVectorToEnu(linear_w);
    state_.angular_velocity_enu = transform_.xingyingVectorToEnu(angular_w);
    state_.twist_received = true;
    last_twist_receive_ns_ = receive_time_ns;
    return true;
}

bool DataIntegrator::updateMavrosOdometry(const nav_msgs::msg::Odometry &msg)
{
    const Eigen::Vector3d position_enu(
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z);
    const Eigen::Vector3d velocity_enu(
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z);
    Eigen::Quaterniond orientation_enu(
        msg.pose.pose.orientation.w,
        msg.pose.pose.orientation.x,
        msg.pose.pose.orientation.y,
        msg.pose.pose.orientation.z);

    if (!position_enu.allFinite() || !velocity_enu.allFinite() ||
        !orientation_enu.coeffs().allFinite() || orientation_enu.norm() < 1e-9)
    {
        return false;
    }

    state_.position_enu = position_enu;
    state_.velocity_enu = velocity_enu;
    state_.orientation_enu = orientation_enu.normalized();
    state_.pose_received = true;
    state_.twist_received = true;
    return true;
}

bool DataIntegrator::xingyingPoseFresh(std::int64_t now_ns) const
{
    return state_.pose_received &&
        (now_ns - last_pose_receive_ns_) / kNanosecondsPerSecond <= timeout_s_;
}

const IntegratedState &DataIntegrator::state() const
{
    return state_;
}

void DataIntegrator::reset()
{
    state_ = IntegratedState{};
    last_pose_valid_ = false;
    last_position_enu_.setZero();
    last_pose_stamp_ns_ = 0;
    last_pose_receive_ns_ = 0;
    last_twist_receive_ns_ = 0;
}

std::int64_t DataIntegrator::stampToNanoseconds(const builtin_interfaces::msg::Time &stamp)
{
    return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

}  // namespace trajectory_generator
