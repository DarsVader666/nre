#ifndef MODEL_PREDICTIVE_CONTROL_H
#define MODEL_PREDICTIVE_CONTROL_H

#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>

// ========== acados 头文件 ==========
extern "C"
{
#include "acados/utils/print.h"
#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"
#include "quadrotor_nmpc_model/quadrotor_nmpc_model.h"
#include "acados_solver_quadrotor_nmpc.h"
}

struct TrajectoryPoint
{
    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
    Eigen::Vector3d acceleration;
    double time;

    TrajectoryPoint()
        : position(Eigen::Vector3d::Zero()),
          velocity(Eigen::Vector3d::Zero()),
          acceleration(Eigen::Vector3d::Zero()),
          time(0.0) {}
};

class ReferenceTrajectory
{
public:
    std::vector<TrajectoryPoint> points;
    int N;
    double dt;

    ReferenceTrajectory(int horizon = 20, double time_step = 0.04)
        : N(horizon), dt(time_step)
    {
        points.resize(N);
    }

    void setPoint(int i, const Eigen::Vector3d &pos,
                  const Eigen::Vector3d &vel,
                  const Eigen::Vector3d &acc)
    {
        if (i >= 0 && i < N) {
            points[i].position = pos;
            points[i].velocity = vel;
            points[i].acceleration = acc;
            points[i].time = i * dt;
        }
    }

    const TrajectoryPoint &getPoint(int i) const {
        return points[i];
    }

    void clear() {
        for (auto &p : points) {
            p.position.setZero();
            p.velocity.setZero();
            p.acceleration.setZero();
            p.time = 0.0;
        }
    }
};

class MPCController
{
public:
    MPCController(std::shared_ptr<rclcpp::Node> node);
    ~MPCController();

    void setReferenceTrajectory(const ReferenceTrajectory &ref_traj);

    void computeControl(
        const Eigen::Vector3d &current_pos,
        const Eigen::Vector3d &current_vel,
        const Eigen::Vector3d &current_euler,
        double &thrust_output,
        Eigen::Vector3d &angular_vel_output);

    // 物理参数
    double mass_;
    double g_;

private:
    std::shared_ptr<rclcpp::Node> node_;  // ROS2节点指针
    quadrotor_nmpc_solver_capsule *acados_capsule_;
    
    int nx_;
    int nu_;
    int N_;

    ReferenceTrajectory ref_trajectory_;
    
    struct DesiredAttitude {
        double roll;
        double pitch;
        double yaw;
        double thrust;
    };

    DesiredAttitude computeDesiredAttitude(
        const Eigen::Vector3d &target_acc,
        double current_yaw) const;
};

#endif // MODEL_PREDICTIVE_CONTROL_H