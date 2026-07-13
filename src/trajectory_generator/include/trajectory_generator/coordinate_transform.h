#ifndef TRAJECTORY_GENERATOR_COORDINATE_TRANSFORM_H
#define TRAJECTORY_GENERATOR_COORDINATE_TRANSFORM_H

#include <Eigen/Geometry>

class CoordinateTransform
{
public:
    CoordinateTransform();

    bool xingyingPoseToEnu(const Eigen::Vector3d &position_w,
                           const Eigen::Quaterniond &orientation_raw,
                           Eigen::Vector3d &position_enu,
                           Eigen::Quaterniond &orientation_enu) const;

    Eigen::Vector3d xingyingVectorToEnu(const Eigen::Vector3d &vector_w) const;

    static Eigen::Vector3d bodyVectorToEnu(
        const Eigen::Vector3d &vector_body,
        const Eigen::Quaterniond &orientation_enu);

private:
    Eigen::Vector3d origin_w_;
    Eigen::Matrix3d rotation_world_to_enu_;
};

#endif  // TRAJECTORY_GENERATOR_COORDINATE_TRANSFORM_H
