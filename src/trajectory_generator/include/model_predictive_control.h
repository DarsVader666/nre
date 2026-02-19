#ifndef MODEL_PREDICTIVE_CONTROL_H
#define MODEL_PREDICTIVE_CONTROL_H

#include <Eigen/Eigen>
#include <Eigen/Dense>
#include <casadi/casadi.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <vector>
#include <ros/ros.h>

class MPCController
{
public:
    MPCController();
    // 计算控制输出
    void computeControl(
        const Eigen::Vector3d &current_pos,   // 当前位置
        const Eigen::Vector3d &current_vel,   // 当前速度
        const Eigen::Vector3d &current_euler, // 当前欧拉角 [roll, pitch, yaw]
        const Eigen::Vector3d &target_pos,    // 目标位置
        const Eigen::Vector3d &target_vel,    // 目标速度
        double &thrust_output,                // 输出：推力
        Eigen::Vector3d &angular_vel_output   // 输出：角速度[rad/s]
    );

    // 空气动力学常量设置
    void setDragCoefficient(double k_drag);

    // 扰动估计值
    void setDisturbance(const Eigen::Vector3d &disturbance);

    // 设置参考轨迹
    void setReferenceTrajectory(const nav_msgs::Path &trajectory);

    // 设置MPC参数
    void setParameter(int horizon, double dt,
                      const Eigen::MatrixXd &Q,
                      const Eigen::MatrixXd &R);

    double mass_; // 无人机质量 (kg)
    double g_;    // 重力加速度

private:
    // MPC参数
    int N_;     // 预测时域长度
    double dt_; // 采样时间
    Eigen::Vector3d g_vec_;
    Eigen::Matrix3d A_drag_; // 空气阻力系数矩阵
    Eigen::Vector3d d_; // 扰动噪声

    // 权重矩阵
    Eigen::MatrixXd Q_;  // 状态权重 (9x9)
    Eigen::MatrixXd R_;  // 控制权重 (4x4)
    Eigen::MatrixXd Qf_; // 终端权重 (9x9)

    // 状态空间
    //  状态: x = [px, py, pz, vx, vy, vz, φ, θ, ψ]^T (9维)
    //  控制: u = [T, ωx, ωy, ωz]^T (4维)

    // 约束
    double T_min_, T_max_; // 推力范围 [N]
    double omega_max_;     // 角速度上限 [rad/s]

    // CasADi核心变量
    casadi::Function solver_; // NLP求解器
    casadi::Function F_rk4_;  // RK4积分函数
    bool solver_initialized_; // 求解器是否已初始化

    // 热启动
    std::vector<double> u_prev_; // 用上次的控制序列初始化

    // ========== 内部函数 ==========

    /**
     * @brief 构建CasADi的RK4积分函数
     * 使用符号计算，一次构建，反复使用
     */
    void buildRK4Function();

    /**
     * @brief 构建NLP求解器
     * 定义优化变量、代价函数、约束
     */
    void buildNLPSolver();

    /**
     * @brief 符号动力学（给CasADi用）
     * v̇ = R*[0,0,T/m]^T - g - A*v + d
     *
     * @param x CasADi符号状态 (9维)
     * @param u CasADi符号控制 (4维)
     * @return 状态导数 dx/dt (9维)
     */
    casadi::MX dynamics_casadi(const casadi::MX &x, const casadi::MX &u);

    /**
     * @brief 欧拉角转旋转矩阵（CasADi符号版本）
     */
    casadi::MX eulerToR_casadi(const casadi::MX &euler);

    /**
     * @brief 欧拉角速度转换矩阵W（CasADi符号版本）
     */
    casadi::MX getW_casadi(const casadi::MX &euler);

    // 参考轨迹
    std::vector<Eigen::VectorXd> ref_trajectory_; // 参考状态序列

    // 内部函数，eigen版本（用于调试和初始化）
    Eigen::VectorXd predictState(const Eigen::VectorXd &x, // 预测状态
                                 const Eigen::VectorXd &u);
    Eigen::Matrix3d eulerToRotationMatrix(const Eigen::Vector3d &euler);
    // 计算欧拉角速度转换矩阵
    Eigen::Matrix3d getEulerRateMatrix(const Eigen::Vector3d &euler);
};

#endif