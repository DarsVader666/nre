#include "model_predictive_control.h"
#include <iostream>

using namespace Eigen;

// ============================================================
// 构造函数
// ============================================================
MPCController::MPCController()
{
    ROS_INFO("========================================");
    ROS_INFO("Initializing acados NMPC controller...");
    
    // 物理参数
    mass_ = 1.535;
    g_ = 9.81;
    
    // 维度
    nx_ = 9;   // [px, py, pz, vx, vy, vz, roll, pitch, yaw]
    nu_ = 4;   // [T, wx, wy, wz]
    N_ = 20;   // 预测步数
    
    // ========== 创建acados capsule ==========
    acados_capsule_ = quadrotor_nmpc_acados_create_capsule();
    
    if (acados_capsule_ == nullptr) {
        ROS_FATAL("Failed to create acados capsule!");
        throw std::runtime_error("acados capsule creation failed");
    }
    
    // ========== 创建求解器 ==========
    int status = quadrotor_nmpc_acados_create(acados_capsule_);
    
    if (status != 0) {
        ROS_FATAL("quadrotor_nmpc_acados_create() returned status %d", status);
        throw std::runtime_error("acados solver creation failed");
    }
    
    ROS_INFO("✓ acados solver created successfully");
    ROS_INFO("  Horizon: %d steps (1.0 s)", N_);
    ROS_INFO("  State dim: %d", nx_);
    ROS_INFO("  Control dim: %d", nu_);
    ROS_INFO("  Solver: SQP_RTI (1 iteration)");
    ROS_INFO("  QP solver: HPIPM");
    ROS_INFO("========================================");
}

// ============================================================
// 析构函数
// ============================================================
MPCController::~MPCController()
{
    if (acados_capsule_ != nullptr) {
        quadrotor_nmpc_acados_free(acados_capsule_);
        quadrotor_nmpc_acados_free_capsule(acados_capsule_);
        ROS_INFO("acados solver freed");
    }
}

// ============================================================
// 主计算函数
// ============================================================
void MPCController::computeControl(
    const Vector3d &current_pos,
    const Vector3d &current_vel,
    const Vector3d &current_euler,
    const Vector3d &target_pos,
    const Vector3d &target_vel,
    double &thrust_output,
    Vector3d &angular_vel_output)
{
    // ========== 1. 构造当前状态 x0 ==========
    double x0[9];
    x0[0] = current_pos(0);   // px
    x0[1] = current_pos(1);   // py
    x0[2] = current_pos(2);   // pz
    x0[3] = current_vel(0);   // vx
    x0[4] = current_vel(1);   // vy
    x0[5] = current_vel(2);   // vz
    x0[6] = current_euler(0); // roll
    x0[7] = current_euler(1); // pitch
    x0[8] = current_euler(2); // yaw
    
    // 设置初始状态约束
    ocp_nlp_constraints_model_set(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_in,
        acados_capsule_->nlp_out,
        0,      // stage 0
        "lbx",  // 下界
        x0
    );
    
    ocp_nlp_constraints_model_set(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_in,
        acados_capsule_->nlp_out,
        0,   // stage 0
        "ubx",  // 上界
        x0
    );
    
    // ========== 2. 设置参考轨迹 yref ==========
    // yref = [px, py, pz, vx, vy, vz, roll, pitch, yaw, T, wx, wy, wz]
    //         0   1   2   3   4   5   6     7      8     9  10  11  12
    double yref[13];
    
    // 目标位置和速度
    yref[0] = target_pos(0);
    yref[1] = target_pos(1);
    yref[2] = target_pos(2);
    yref[3] = target_vel(0);
    yref[4] = target_vel(1);
    yref[5] = target_vel(2);
    
    // 目标姿态：水平 (roll=0, pitch=0, yaw=current)
    yref[6] = 0.0;
    yref[7] = 0.0;
    yref[8] = current_euler(2);  // 保持当前yaw
    
    // 目标控制：悬停
    yref[9] = mass_ * g_;  // 推力 = mg
    yref[10] = 0.0;        // wx = 0
    yref[11] = 0.0;        // wy = 0
    yref[12] = 0.0;        // wz = 0
    
    // 设置所有中间步的参考
    for (int i = 0; i < N_; i++) {
        ocp_nlp_cost_model_set(
            acados_capsule_->nlp_config,
            acados_capsule_->nlp_dims,
            acados_capsule_->nlp_in,
            i,
            "yref",
            yref
        );
    }
    
    // 终端步参考（只有状态，没有控制）
    double yref_e[9];
    for (int i = 0; i < 9; i++) {
        yref_e[i] = yref[i];
    }
    
    ocp_nlp_cost_model_set(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_in,
        N_,  // 终端步
        "yref",
        yref_e
    );
    
    // ========== 3. 求解 ==========
    ros::Time t_start = ros::Time::now();
    
    int status = quadrotor_nmpc_acados_solve(acados_capsule_);
    
    double solve_time_ms = (ros::Time::now() - t_start).toSec() * 1000.0;
    
    // ========== 4. 获取最优控制 u0 ==========
    double u_opt[4];
    
    ocp_nlp_out_get(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_out,
        0,    // stage 0
        "u",  // 控制变量
        u_opt
    );
    
    thrust_output = u_opt[0];
    angular_vel_output(0) = u_opt[1];
    angular_vel_output(1) = u_opt[2];
    angular_vel_output(2) = u_opt[3];
    
    // ========== 5. 调试输出 ==========
    static int count = 0;
    if (count++ % 10 == 0) {
        Vector3d pos_err = target_pos - current_pos;
        Vector3d vel_err = target_vel - current_vel;
        
        const char* status_str = (status == 0) ? "SUCCESS" : "FAILED";
        
        ROS_INFO("=== acados NMPC [%.2f ms] Status: %s ===",
                 solve_time_ms, status_str);
        ROS_INFO("  Thrust: %.2f N (%.0f%%)", 
                 thrust_output, 
                 thrust_output / (mass_ * g_ *2) * 100);
        ROS_INFO("  AngVel: [%.2f, %.2f, %.2f] rad/s",
                 angular_vel_output(0),
                 angular_vel_output(1),
                 angular_vel_output(2));
        ROS_INFO("  PosErr: %.3f m | VelErr: %.3f m/s",
                 pos_err.norm(), vel_err.norm());
    }
    
    // 警告：如果求解失败
    if (status != 0) {
        ROS_WARN("acados solver returned status %d", status);
    }
}