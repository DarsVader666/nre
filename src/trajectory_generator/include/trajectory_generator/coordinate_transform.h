#ifndef TRAJECTORY_GENERATOR_COORDINATE_TRANSFORM_H
#define TRAJECTORY_GENERATOR_COORDINATE_TRANSFORM_H

#include <Eigen/Geometry>

namespace trajectory_generator
{

struct XingyingCalibration
{
    XingyingCalibration();

    Eigen::Vector3d origin_w;
    Eigen::Matrix3d rotation_calibration_raw;
};

// Pure coordinate math. This class deliberately has no ROS publishers or state.
class CoordinateTransform
{
public:
    explicit CoordinateTransform(const XingyingCalibration &calibration = XingyingCalibration());

    bool xingyingPoseToEnu(const Eigen::Vector3d &position_w,
                           const Eigen::Quaterniond &orientation_raw,
                           Eigen::Vector3d &position_enu,
                           Eigen::Quaterniond &orientation_enu) const;

    // The current Xingying twist topic is already expressed in the ENU axes.
    Eigen::Vector3d xingyingVectorToEnu(const Eigen::Vector3d &vector_w) const;

    static Eigen::Vector3d enuToNed(const Eigen::Vector3d &vector_enu);
    static Eigen::Vector3d nedToEnu(const Eigen::Vector3d &vector_ned);
    static Eigen::Quaterniond nedFrdToEnuFlu(const Eigen::Quaterniond &orientation_ned_frd);

private:
    XingyingCalibration calibration_;
};

}  // namespace trajectory_generator

#endif  // TRAJECTORY_GENERATOR_COORDINATE_TRANSFORM_H
