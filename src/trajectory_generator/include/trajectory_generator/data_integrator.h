#ifndef TRAJECTORY_GENERATOR_DATA_INTEGRATOR_H
#define TRAJECTORY_GENERATOR_DATA_INTEGRATOR_H

#include <cstdint>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "trajectory_generator/coordinate_transform.h"

namespace trajectory_generator
{

struct IntegratedState
{
    Eigen::Vector3d position_enu{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity_enu{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity_enu{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation_enu{Eigen::Quaterniond::Identity()};
    bool pose_received{false};
    bool twist_received{false};
};

// Combines pose and twist samples into the state consumed by the NMPC layer.
class DataIntegrator
{
public:
    explicit DataIntegrator(CoordinateTransform transform = CoordinateTransform(),
                            double timeout_s = 0.5,
                            bool estimate_velocity_from_pose = true);

    bool updateXingyingPose(const geometry_msgs::msg::PoseStamped &msg,
                            std::int64_t receive_time_ns);
    bool updateXingyingTwist(const geometry_msgs::msg::TwistStamped &msg,
                             std::int64_t receive_time_ns);
    bool updateMavrosOdometry(const nav_msgs::msg::Odometry &msg);

    bool xingyingPoseFresh(std::int64_t now_ns) const;
    const IntegratedState &state() const;
    void reset();

private:
    static std::int64_t stampToNanoseconds(const builtin_interfaces::msg::Time &stamp);

    CoordinateTransform transform_;
    IntegratedState state_;
    double timeout_s_;
    bool estimate_velocity_from_pose_;
    bool last_pose_valid_{false};
    Eigen::Vector3d last_position_enu_{Eigen::Vector3d::Zero()};
    std::int64_t last_pose_stamp_ns_{0};
    std::int64_t last_pose_receive_ns_{0};
    std::int64_t last_twist_receive_ns_{0};
};

}  // namespace trajectory_generator

#endif  // TRAJECTORY_GENERATOR_DATA_INTEGRATOR_H
