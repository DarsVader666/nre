#include "model_predictive_control.h"
#include <iostream>

using namespace Eigen;

// ============================================================
// 构造函数
// ============================================================
MPCController::MPCController() : ref_trajectory_(20, 0.04)
{
    ROS_INFO("========================================");
    ROS_INFO("Initializing acados NMPC controller...");

    // 物理参数
    mass_ = 1.535;
    g_ = 9.81;

    // 维度
    nx_ = 9; // [px, py, pz, vx, vy, vz, roll, pitch, yaw]
    nu_ = 4; // [T, wx, wy, wz]
    N_ = 20; // 预测步数

    // ========== 创建acados capsule ==========
    acados_capsule_ = quadrotor_nmpc_acados_create_capsule();

    if (acados_capsule_ == nullptr)
    {
        ROS_FATAL("Failed to create acados capsule!");
        throw std::runtime_error("acados capsule creation failed");
    }

    // ========== 创建求解器 ==========
    int status = quadrotor_nmpc_acados_create(acados_capsule_);

    if (status != 0)
    {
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
    if (acados_capsule_ != nullptr)
    {
        quadrotor_nmpc_acados_free(acados_capsule_);
        quadrotor_nmpc_acados_free_capsule(acados_capsule_);
        ROS_INFO("acados solver freed");
    }
}

// ============================================================
// 新方法：设置参考轨迹序列
// ============================================================
void MPCController::setReferenceTrajectory(const ReferenceTrajectory &ref_traj)
{
    ref_trajectory_ = ref_traj;
}

// ============================================================
// 辅助方法：从加速度计算期望姿态和推力
// ============================================================
MPCController::DesiredAttitude MPCController::computeDesiredAttitude(
    const Vector3d &target_acc,
    double current_yaw) const
{
    DesiredAttitude result;

    // 加上重力补偿
    double ax = target_acc(0);
    double ay = target_acc(1);
    double az = target_acc(2) + g_;

    // 期望推力大小
    double thrust = mass_ * sqrt(ax * ax + ay * ay + az * az);

    // 限幅
    double thrust_min = mass_ * g_ * 0.5;
    double thrust_max = mass_ * g_ * 2.0;
    thrust = std::max(thrust_min, std::min(thrust_max, thrust));

    // 反解姿态角
    double roll = 0.0, pitch = 0.0;

    if (thrust > 0.1)
    {
        double sin_roll = -ay * mass_ / thrust;
        double sin_pitch = ax * mass_ / thrust;

        // 限幅到[-1, 1]
        sin_roll = std::max(-1.0, std::min(1.0, sin_roll));
        sin_pitch = std::max(-1.0, std::min(1.0, sin_pitch));

        roll = asin(sin_roll);
        pitch = asin(sin_pitch);

        // 限幅到±25度
        const double max_tilt = 25.0 * M_PI / 180.0;
        roll = std::max(-max_tilt, std::min(max_tilt, roll));
        pitch = std::max(-max_tilt, std::min(max_tilt, pitch));
    }

    result.roll = roll;
    result.pitch = pitch;
    result.yaw = current_yaw;
    result.thrust = thrust;

    return result;
}

// ============================================================
// 主计算函数
// ============================================================
void MPCController::computeControl(
    const Vector3d &current_pos,
    const Vector3d &current_vel,
    const Vector3d &current_euler,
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
        0,     // stage 0
        "lbx", // 下界
        x0);

    ocp_nlp_constraints_model_set(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_in,
        acados_capsule_->nlp_out,
        0,     // stage 0
        "ubx", // 上界
        x0);


     // ========== 2. 🔥 设置预测窗内的参考轨迹 ==========
    for (int i = 0; i < N_; i++) {
        const TrajectoryPoint& pt = ref_trajectory_.getPoint(i);
        
        // 计算期望姿态和推力
        DesiredAttitude desired = computeDesiredAttitude(
            pt.acceleration, current_euler(2));
        
        // 构造yref
        double yref[13];
        yref[0] = pt.position(0);
        yref[1] = pt.position(1);
        yref[2] = pt.position(2);
        yref[3] = pt.velocity(0);
        yref[4] = pt.velocity(1);
        yref[5] = pt.velocity(2);
        yref[6] = desired.roll;
        yref[7] = desired.pitch;
        yref[8] = desired.yaw;
        yref[9] = desired.thrust;
        yref[10] = 0.0;  // wx
        yref[11] = 0.0;  // wy
        yref[12] = 0.0;  // wz
        
        // 设置第i步的参考
        ocp_nlp_cost_model_set(
            acados_capsule_->nlp_config,
            acados_capsule_->nlp_dims,
            acados_capsule_->nlp_in,
            i,
            "yref",
            yref);
    }
    
    
    // 终端步参考（使用最后一个轨迹点）
    const TrajectoryPoint &terminal_pt = ref_trajectory_.getPoint(N_ - 1);
    DesiredAttitude terminal_att = computeDesiredAttitude(
        terminal_pt.acceleration, current_euler(2));

    double yref_e[9];
    yref_e[0] = terminal_pt.position(0);
    yref_e[1] = terminal_pt.position(1);
    yref_e[2] = terminal_pt.position(2);
    yref_e[3] = terminal_pt.velocity(0);
    yref_e[4] = terminal_pt.velocity(1);
    yref_e[5] = terminal_pt.velocity(2);
    yref_e[6] = terminal_att.roll;
    yref_e[7] = terminal_att.pitch;
    yref_e[8] = terminal_att.yaw;

    ocp_nlp_cost_model_set(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_in,
        N_,
        "yref",
        yref_e);

    // ========== 3. 求解 ==========
    ros::Time t_start = ros::Time::now();
    int status = quadrotor_nmpc_acados_solve(acados_capsule_);
    double solve_time_ms = (ros::Time::now() - t_start).toSec() * 1000.0;

    // ========== 4. 获取最优控制 ==========
    double u_opt[4];
    ocp_nlp_out_get(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_out,
        0, "u", u_opt);

    thrust_output = u_opt[0];
    angular_vel_output(0) = u_opt[1];
    angular_vel_output(1) = u_opt[2];
    angular_vel_output(2) = u_opt[3];

    ocp_nlp_out_get(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_out,
        0,   // stage 0
        "u", // 控制变量
        u_opt);

    thrust_output = u_opt[0];
    angular_vel_output(0) = u_opt[1];
    angular_vel_output(1) = u_opt[2];
    angular_vel_output(2) = u_opt[3];

    // ========== 5. 调试输出 ==========
    static int count = 0;
    if (count++ % 10 == 0)
    {
        const TrajectoryPoint &ref_now = ref_trajectory_.getPoint(0);
        Vector3d pos_err = ref_now.position - current_pos;
        Vector3d vel_err = ref_now.velocity - current_vel;

        ROS_INFO("=== NMPC [%.1f ms] ===", solve_time_ms);
        ROS_INFO("  RefWindow: t+0 → t+%.2fs", (N_ - 1) * ref_trajectory_.dt);
        ROS_INFO("  Thrust: %.2f N", thrust_output);
        ROS_INFO("  AngVel: [%.2f, %.2f, %.2f]",
                 angular_vel_output(0),
                 angular_vel_output(1),
                 angular_vel_output(2));
        ROS_INFO("  Errors: Pos=%.3f m, Vel=%.3f m/s",
                 pos_err.norm(), vel_err.norm());
    }

    if (status != 0)
    {
        ROS_WARN("Solver status: %d", status);
    }
}