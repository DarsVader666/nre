#include "trajectory_generator/model_predictive_control.h"
#include <chrono>
#include <iostream>

using namespace Eigen;



MPCController::MPCController(std::shared_ptr<rclcpp::Node> node)
    : node_(node), ref_trajectory_(20, 0.04)
{
    RCLCPP_INFO(node_->get_logger(), "========================================");
    RCLCPP_INFO(node_->get_logger(), "Initializing acados NMPC controller...");

    //物理参数
    mass_ = 2.0;
    g_ = 9.81;

    //维度
    nx_ = 9;
    nu_ = 4;
    N_ = 20;

    // ========== 创建acados capsule ==========
    acados_capsule_ = quadrotor_nmpc_acados_create_capsule();

    if (acados_capsule_ == nullptr) {
        RCLCPP_FATAL(node_->get_logger(), "Failed to create acados capsule!");
        throw std::runtime_error("acados capsule creation failed");
    }

    //创建求解器
    int status = quadrotor_nmpc_acados_create(acados_capsule_);
    if (status != 0) {
        RCLCPP_FATAL(node_->get_logger(), 
                    "quadrotor_nmpc_acados_create() returned status %d", status);
        throw std::runtime_error("acados solver creation failed");
    }

    RCLCPP_INFO(node_->get_logger(), "✓ acados solver created successfully");
    RCLCPP_INFO(node_->get_logger(), "  Horizon: %d steps (0.8 s)", N_);
    RCLCPP_INFO(node_->get_logger(), "  State dim: %d", nx_);
    RCLCPP_INFO(node_->get_logger(), "  Control dim: %d", nu_);
    RCLCPP_INFO(node_->get_logger(), "  Solver: SQP_RTI (1 iteration)");
    RCLCPP_INFO(node_->get_logger(), "  QP solver: HPIPM");
    RCLCPP_INFO(node_->get_logger(), "========================================");
}

//析构函数
MPCController::~MPCController()
{
    if (acados_capsule_ != nullptr) {
        quadrotor_nmpc_acados_free(acados_capsule_);
        quadrotor_nmpc_acados_free_capsule(acados_capsule_);
        RCLCPP_INFO(node_->get_logger(), "acados solver freed");
    }
}

//设置参考轨迹序列
void MPCController::setReferenceTrajectory(const ReferenceTrajectory &ref_traj)
{
    ref_trajectory_ = ref_traj;
}

//从加速度计算期望姿态和推力
MPCController::DesiredAttitude MPCController::computeDesiredAttitude(
    const Vector3d &target_acc,
    double current_yaw) const
{
    DesiredAttitude result;

    //重力补偿
    double ax = target_acc(0);
    double ay = target_acc(1);
    double az = target_acc(2) + g_;

    //期望推力大小
    double thrust = mass_ * sqrt(ax * ax + ay * ay + az * az);

    //限幅
    double thrust_min = mass_ * g_ * 0.5;
    double thrust_max = mass_ * g_ * 2.0;
    thrust = std::max(thrust_min, std::min(thrust_max, thrust));

    //反解姿态角
    double roll = 0.0, pitch = 0.0;

    if (thrust > 0.1) {
        double sin_roll = -ay * mass_ / thrust;
        double sin_pitch = ax * mass_ / thrust;

        sin_roll = std::max(-1.0, std::min(1.0, sin_roll));
        sin_pitch = std::max(-1.0, std::min(1.0, sin_pitch));

        roll = asin(sin_roll);
        pitch = asin(sin_pitch);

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

//主计算函数
void MPCController::computeControl(
    const Vector3d &current_pos,
    const Vector3d &current_vel,
    const Vector3d &current_euler,
    double &thrust_output,
    Vector3d &angular_vel_output)
{
    double x0[9];
    x0[0] = current_pos(0);
    x0[1] = current_pos(1);
    x0[2] = current_pos(2);
    x0[3] = current_vel(0);
    x0[4] = current_vel(1);
    x0[5] = current_vel(2);
    x0[6] = current_euler(0);
    x0[7] = current_euler(1);
    x0[8] = current_euler(2);
    //std::cout<<"current state: "<<x0[0]<<" "<<x0[1]<<" "<<x0[2]<<" | "<<x0[3]<<" "<<x0[4]<<" "<<x0[5]<<" | "<<x0[6]<<" "<<x0[7]<<" "<<x0[8]<<std::endl;
    ocp_nlp_constraints_model_set(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_in,
        acados_capsule_->nlp_out,
        0, "lbx", x0);

    ocp_nlp_constraints_model_set(
        acados_capsule_->nlp_config,
        acados_capsule_->nlp_dims,
        acados_capsule_->nlp_in,
        acados_capsule_->nlp_out,
        0, "ubx", x0);
    // 🔥 设置预测窗内的参考轨迹
    for (int i = 0; i < N_; i++) {
        const TrajectoryPoint& pt = ref_trajectory_.getPoint(i);
        
        DesiredAttitude desired = computeDesiredAttitude(
            pt.acceleration, current_euler(2));
        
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
        yref[9] = desired.thrust;  // 期望推力（重力补偿）
        yref[10] = 0.0;
        yref[11] = 0.0;
        yref[12] = 0.0;
        ocp_nlp_cost_model_set(
            acados_capsule_->nlp_config,
            acados_capsule_->nlp_dims,
            acados_capsule_->nlp_in,
            i, "yref", yref);
        // std::cout<<yref[0]<<" "<<yref[1]<<" "<<yref[2]<<" | "<<yref[3]<<" "<<yref[4]<<" "<<yref[5]<<" | "<<yref[6]<<" "<<yref[7]<<" "<<yref[8]<<" | "<<yref[9]<<std::endl;
        // std::cout<<"--------------------------------------"<<std::endl;
         //std::cout<<"desired trust: "<<desired.thrust<<std::endl;
        // std::cout<<"--------------------------------------"<<std::endl;
    }

    // 终端步参考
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
        N_, "yref", yref_e);

    // 求解
    const auto t_start = std::chrono::steady_clock::now();
    int status = quadrotor_nmpc_acados_solve(acados_capsule_);
    const double solve_time_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_start).count();

    if (status != 0) {
        thrust_output = mass_ * g_;
        angular_vel_output.setZero();
        RCLCPP_WARN(node_->get_logger(), "Solver status: %d, using hover fallback", status);
        return;
    }

    // 获取最优控制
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
    // std::cout<<"u_opt: "<<u_opt[0]<<" | "<<u_opt[1]<<" "<<u_opt[2]<<" "<<u_opt[3]<<std::endl;
    // 调试输出
    static int count = 0;
    if (count++ % 10 == 0) {
        const TrajectoryPoint &ref_now = ref_trajectory_.getPoint(0);
        Vector3d pos_err = ref_now.position - current_pos;
        Vector3d vel_err = ref_now.velocity - current_vel;

        RCLCPP_INFO(node_->get_logger(), "=== NMPC [%.1f ms] ===", solve_time_ms);
        RCLCPP_INFO(node_->get_logger(), "  RefWindow: t+0 → t+%.2fs", 
                   (N_ - 1) * ref_trajectory_.dt);
        RCLCPP_INFO(node_->get_logger(), "  Thrust: %.2f N", thrust_output);
        RCLCPP_INFO(node_->get_logger(), "  AngVel: [%.2f, %.2f, %.2f]",
                   angular_vel_output(0), angular_vel_output(1), angular_vel_output(2));
        RCLCPP_INFO(node_->get_logger(), "  Errors: Pos=%.3f m, Vel=%.3f m/s",
                   pos_err.norm(), vel_err.norm());
    }
}
