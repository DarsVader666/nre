#include "trajectory_generator/coordinate_transform.h"

CoordinateTransform::CoordinateTransform()
    : origin_w_(-1.471546, -1.211355, 0.159175)
{
    Eigen::Quaterniond calibration_quaternion(
        -0.226444, 0.772687, -0.045688, 0.591262);  // Eigen order: w, x, y, z
    calibration_quaternion.normalize();
    rotation_world_to_enu_ = calibration_quaternion.toRotationMatrix().transpose();
}

bool CoordinateTransform::xingyingPoseToEnu(const Eigen::Vector3d &position_w,
                                             const Eigen::Quaterniond &orientation_raw,
                                             Eigen::Vector3d &position_enu,
                                             Eigen::Quaterniond &orientation_enu) const
{
    if (!position_w.allFinite() || !orientation_raw.coeffs().allFinite() ||
        orientation_raw.norm() < 1e-9)
    {
        return false;
    }

    const Eigen::Quaterniond normalized_raw = orientation_raw.normalized();

    // Verified Xingying world-frame -> vehicle ENU calibration.
    position_enu = rotation_world_to_enu_ * (position_w - origin_w_);
    const Eigen::Matrix3d rotation_flu_enu =
        rotation_world_to_enu_ * normalized_raw.toRotationMatrix();
    orientation_enu = Eigen::Quaterniond(rotation_flu_enu).normalized();
    return true;
}

Eigen::Vector3d CoordinateTransform::xingyingVectorToEnu(
    const Eigen::Vector3d &vector_w) const
{
    return rotation_world_to_enu_ * vector_w;
}

Eigen::Vector3d CoordinateTransform::bodyVectorToEnu(
    const Eigen::Vector3d &vector_body,
    const Eigen::Quaterniond &orientation_enu)
{
    return orientation_enu.normalized() * vector_body;
}
