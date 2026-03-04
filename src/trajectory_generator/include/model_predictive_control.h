#ifndef MODEL_PREDICTIVE_CONTROL_H
#define MODEL_PREDICTIVE_CONTROL_H

#include <Eigen/Eigen>
#include <ros/ros.h>

// ========== acados 头文件 ==========
extern "C" {
#include "acados/utils/print.h"
#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"
#include "quadrotor_nmpc_model/quadrotor_nmpc_model.h"
#include "acados_solver_quadrotor_nmpc.h"
}

class MPCController
{
public:
    MPCController();
    ~MPCController();

    // 主计算函数
    void computeControl(
        const Eigen::Vector3d &current_pos,
        const Eigen::Vector3d &current_vel,
        const Eigen::Vector3d &current_euler,
        const Eigen::Vector3d &target_pos,
        const Eigen::Vector3d &target_vel,
        double &thrust_output,
        Eigen::Vector3d &angular_vel_output);

    // 物理参数（公开，供control.cpp访问）
    double mass_;
    double g_;

private:
    // acados capsule指针
    quadrotor_nmpc_solver_capsule *acados_capsule_;
    
    // 维度
    int nx_;  // 状态维度 = 9
    int nu_;  // 控制维度 = 4
    int N_;   // 预测步数 = 10
};

#endif