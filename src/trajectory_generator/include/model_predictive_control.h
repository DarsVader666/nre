#ifndef MODEL_PREDICTIVE_CONTROL_H
#define MODEL_PREDICTIVE_CONTROL_H

#include <Eigen/Eigen>
#include <ros/ros.h>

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
    double time; // 相对时间

    TrajectoryPoint()
        : position(Eigen::Vector3d::Zero()),
          velocity(Eigen::Vector3d::Zero()),
          acceleration(Eigen::Vector3d::Zero()),
          time(0.0) {}
};

class ReferenceTrajectory
{
public:
    std::vector<TrajectoryPoint> points; // 预测窗内的轨迹点
    int N;                               // 预测步数
    double dt;                           // 时间步长

    ReferenceTrajectory(int horizon = 20, double time_step = 0.04)
        : N(horizon), dt(time_step)
    {
        points.resize(N);
    }

    // 设置第i个点
    void setPoint(int i, const Eigen::Vector3d &pos,
                  const Eigen::Vector3d &vel,
                  const Eigen::Vector3d &acc)
    {
        if (i >= 0 && i < N)
        {
            points[i].position = pos;
            points[i].velocity = vel;
            points[i].acceleration = acc;
            points[i].time = i * dt;
        }
    }

    // 获取第i个点
    const TrajectoryPoint &getPoint(int i) const
    {
        return points[i];
    }

    // 清空
    void clear()
    {
        for (auto &p : points)
        {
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
    MPCController();
    ~MPCController();

    void setReferenceTrajectory(const ReferenceTrajectory &ref_traj);

    // 主计算函数
    void computeControl(
        const Eigen::Vector3d &current_pos,
        const Eigen::Vector3d &current_vel,
        const Eigen::Vector3d &current_euler,
        double &thrust_output,
        Eigen::Vector3d &angular_vel_output);

    // 物理参数（公开，供control.cpp访问）
    double mass_;
    double g_;

private:
    // acados capsule指针
    quadrotor_nmpc_solver_capsule *acados_capsule_;

    // 维度
    int nx_; // 状态维度 = 9
    int nu_; // 控制维度 = 4
    int N_;  // 预测步数 = 10

    ReferenceTrajectory ref_trajectory_;
    struct DesiredAttitude
    {
        double roll;
        double pitch;
        double yaw;
        double thrust;
    };

    DesiredAttitude computeDesiredAttitude(
        const Eigen::Vector3d &target_acc,
        double current_yaw) const;
};

#endif