#include "trajectory_generator/coordinate_transform.h"

#include <cmath>

namespace trajectory_generator
{

XingyingCalibration::XingyingCalibration()
    : origin_w(-1.471546, -1.211355, 0.159175)
{
    Eigen::Quaterniond calibration_quaternion(
        -0.226444, 0.772687, -0.045688, 0.591262);  // Eigen order: w, x, y, z
    calibration_quaternion.normalize();
    rotation_calibration_raw = calibration_quaternion.toRotationMatrix();
}

CoordinateTransform::CoordinateTransform(const XingyingCalibration &calibration)
    : calibration_(calibration)
{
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

    // Preserved from control.cpp: the verified Xingying -> ENU solution.
    position_enu = position_w - calibration_.origin_w;
    const Eigen::Matrix3d rotation_flu_enu =
        normalized_raw.toRotationMatrix() * calibration_.rotation_calibration_raw.transpose();
    orientation_enu = Eigen::Quaterniond(rotation_flu_enu).normalized();
    return true;
}

Eigen::Vector3d CoordinateTransform::xingyingVectorToEnu(const Eigen::Vector3d &vector_w) const
{
    return vector_w;
}

Eigen::Vector3d CoordinateTransform::enuToNed(const Eigen::Vector3d &vector_enu)
{
    return Eigen::Vector3d(vector_enu.y(), vector_enu.x(), -vector_enu.z());
}

Eigen::Vector3d CoordinateTransform::nedToEnu(const Eigen::Vector3d &vector_ned)
{
    return Eigen::Vector3d(vector_ned.y(), vector_ned.x(), -vector_ned.z());
}

Eigen::Quaterniond CoordinateTransform::nedFrdToEnuFlu(
    const Eigen::Quaterniond &orientation_ned_frd)
{
    const Eigen::Quaterniond rotate_z(Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond rotate_x(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
    const Eigen::Quaterniond ned_to_enu = rotate_x * rotate_z;
    const Eigen::Quaterniond frd_to_flu(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));

    return (ned_to_enu * orientation_ned_frd.normalized() * frd_to_flu).normalized();
}

}  // namespace trajectory_generator
