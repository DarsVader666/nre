#include "model_predictive_control.h"
#include <iostream>
#include <cmath>
#include <stdexcept>
using namespace Eigen;
using namespace casadi;

// 构造函数
MPCController::MPCController()
{
    // MPC参数
    N_ = 10;     // 预测10步
    dt_ = 0.1;   // 100ms采样
    mass_ = 1.5; // 无人机质量1.5kg
    g_ = 9.81;   // 重力加速度

    g_vec_ << 0, 0, -g_; // 重力向量

    double k_drag = 0.15;
    A_drag_ = k_drag * Matrix3d::Identity(); // 空气阻力系数
    d_ = Vector3d::Zero();                   // 扰动初始为0
    // 权重矩阵
    // 状态权重 Q (9x9)
    Q_ = MatrixXd::Identity(9, 9);
    Q_.block<3, 3>(0, 0) *= 10.0; // 位置权重
    Q_.block<3, 3>(3, 3) *= 1.0;  // 速度权重
    Q_.block<3, 3>(6, 6) *= 0.1;  // 姿态权重

    // 控制权重 R (4x4)
    R_ = MatrixXd::Identity(4, 4);
    R_(0, 0) = 0.1;              // 推力权重
    R_.block<3, 3>(1, 1) *= 1.0; // 角速度权重

    // 终端权重（通常设为Q的2倍）
    Qf_ = 2.0 * Q_;

    // 约束
    T_min_ = 0.0;              // 最小推力 0N
    T_max_ = mass_ * g_ * 2.0; // 最大推力 2倍重力
    omega_max_ = 2.0;          // 角速度限制 2 rad/s

    // 初始化热启动
    // 初始为悬停
    u_prev_.resize(N_ * 4, 0.0);
    for (int i = 0; i < N_; i++)
    {
        u_prev_[i * 4 + 0] = mass_ * g_; // 推力平衡重力
    }
    // 构建CasADi求解器
    ROS_INFO("Building CasADi RK4 function...");
    buildRK4Function();

    ROS_INFO("Building NLP solver...");
    buildNLPSolver();

    ROS_INFO("NMPC controller initialized!");
}

// 欧拉角旋转矩阵(CasADi)
MX MPCController::eulerToR_casadi(const MX &euler)
{
    /**
     * 输入: euler = [φ, θ, ψ] (CasADi符号)
     * 输出: R (3x3 CasADi符号矩阵)
     *
     * 旋转顺序: ZYX (yaw-pitch-roll)
     */
    MX phi = euler(0);   // roll
    MX theta = euler(1); // pitch
    MX psi = euler(2);   // yaw

    // 三角函数（CasADi支持符号运算）
    MX cp = cos(phi);
    MX sp = sin(phi);
    MX ct = cos(theta);
    MX st = sin(theta);
    MX cs = cos(psi);
    MX ss = sin(psi);

    // 构建旋转矩阵（按行排列）
    MX R = MX::zeros(3, 3);
    R(0, 0) = cs * ct;
    R(0, 1) = cs * st * sp - ss * cp;
    R(0, 2) = cs * st * cp + ss * sp;
    R(1, 0) = ss * ct;
    R(1, 1) = ss * st * sp + cs * cp;
    R(1, 2) = ss * st * cp - cs * sp;
    R(2, 0) = -st;
    R(2, 1) = ct * sp;
    R(2, 2) = ct * cp;

    return R;
}

// 欧拉角速度转换矩阵W（CasADi符号版本）
MX MPCController::getW_casadi(const MX &euler)
{
    /**
     * 关系: euler_dot = W(euler) * omega
     *
     *        [ 1  sin(φ)tan(θ)  cos(φ)tan(θ) ]
     *   W =  [ 0  cos(φ)        -sin(φ)       ]
     *        [ 0  sin(φ)/cos(θ) cos(φ)/cos(θ) ]
     */
    MX phi = euler(0);
    MX theta = euler(1);

    MX cp = cos(phi);
    MX sp = sin(phi);
    MX ct = cos(theta);
    MX tt = sin(theta) / cos(theta);
    MX W = MX::zeros(3, 3);
    W(0, 0) = 1;
    W(0, 1) = sp * tt;
    W(0, 2) = cp * tt;
    W(1, 0) = 0;
    W(1, 1) = cp;
    W(1, 2) = -sp;
    W(2, 0) = 0;
    W(2, 1) = sp / ct;
    W(2, 2) = cp / ct;

    return W;
}

// 符号动力学
MX MPCController::dynamics_casadi(const MX &x, const MX &u)
{
    /**
     * 完整动力学方程：
     *
     * ṗ = v
     * v̇ = R(euler)*[0,0,T/m]^T - g - A*v + d
     * euler_dot = W(euler)*ω
     *
     * 状态: x = [p(3), v(3), euler(3)]^T
     * 控制: u = [T, ωx, ωy, ωz]^T
     */

    // ========== 提取状态 ==========
    MX p = x(Slice(0, 3));     // 位置 [px,py,pz]
    MX v = x(Slice(3, 6));     // 速度 [vx,vy,vz]
    MX euler = x(Slice(6, 9)); // 欧拉角 [φ,θ,ψ]

    // ========== 提取控制 ==========
    MX T = u(0);               // 推力 [N]
    MX omega = u(Slice(1, 4)); // 角速度 [ωx,ωy,ωz]

    // ========== 1. 旋转矩阵 ==========
    MX R = eulerToR_casadi(euler);

    // ========== 2. 推力加速度（机体z方向转到世界坐标系）==========
    MX thrust_body = MX::zeros(3, 1);
    thrust_body(2) = T / mass_; // 机体坐标系：[0, 0, T/m]^T

    MX thrust_world = MX::mtimes(R, thrust_body); // 世界坐标系的推力加速度

    // ========== 3. 速度导数（你的动力学方程）==========
    // v̇ = R*[0,0,T/m]^T - g - A*v + d
    MX g_vec = MX::zeros(3, 1);
    g_vec(0) = 0;   // x方向重力 = 0
    g_vec(1) = 0;   // y方向重力 = 0
    g_vec(2) = -g_; // z方向重力 = -9.81

    // 空气阻力: A*v (用CasADi表示)
    MX drag = MX::zeros(3, 1);
    drag(0) = A_drag_(0, 0) * v(0);
    drag(1) = A_drag_(1, 1) * v(1);
    drag(2) = A_drag_(2, 2) * v(2);

    // 扰动
    MX dist = MX::zeros(3, 1);
    dist(0) = d_(0);
    dist(1) = d_(1);
    dist(2) = d_(2);

    MX v_dot = thrust_world - g_vec - drag + dist;

    // ========== 4. 欧拉角导数 ==========
    // euler_dot = W(euler) * omega
    MX W = getW_casadi(euler);
    MX euler_dot = MX::mtimes(W, omega);

    // ========== 5. 合并状态导数 ==========
    MX dxdt = MX::vertcat({v, v_dot, euler_dot});
    //       = [ṗ; v̇; euler_dot] (9维)

    return dxdt;
}

// ============================================================
// 构建RK4积分函数
// ============================================================
void MPCController::buildRK4Function()
{
    /**
     * 四阶龙格库塔法（RK4）
     *
     * k1 = f(x, u)
     * k2 = f(x + dt/2*k1, u)
     * k3 = f(x + dt/2*k2, u)
     * k4 = f(x + dt*k3, u)
     * x_next = x + dt/6*(k1 + 2*k2 + 2*k3 + k4)
     */

    // ========== 声明符号变量 ==========
    MX x = MX::sym("x", 9); // 状态 (9维)
    MX u = MX::sym("u", 4); // 控制 (4维)

    // ========== RK4积分 ==========
    double dt = dt_;

    // k1: 当前点的导数
    MX k1 = dynamics_casadi(x, u);

    // k2: 用k1预测中点
    MX k2 = dynamics_casadi(x + dt / 2.0 * k1, u);

    // k3: 用k2预测中点（更准）
    MX k3 = dynamics_casadi(x + dt / 2.0 * k2, u);

    // k4: 用k3预测终点
    MX k4 = dynamics_casadi(x + dt * k3, u);

    // RK4加权平均
    MX x_next = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

    // ========== 创建CasADi函数 ==========
    F_rk4_ = Function("F_rk4",
                      {x, u},      // 输入：状态和控制
                      {x_next},    // 输出：下一步状态
                      {"x", "u"},  // 输入名字
                      {"x_next"}); // 输出名字

    ROS_INFO("RK4 function built successfully.");
}

// ============================================================
// 构建NLP求解器（核心！）
// ============================================================
void MPCController::buildNLPSolver()
{
    /**
     * 构建NMPC优化问题：
     *
     * min  Σ_{k=0}^{N-1} (x[k]-x_ref)^T * Q * (x[k]-x_ref)
     *                   + u[k]^T * R * u[k]
     *    + (x[N]-x_ref)^T * Qf * (x[N]-x_ref)
     *
     * s.t.  x[k+1] = F_rk4(x[k], u[k])   (动力学约束)
     *       x[0]   = x0                   (初始条件)
     *       T_min ≤ u[k,0] ≤ T_max        (推力约束)
     *       -omega_max ≤ u[k,1:3] ≤ omega_max (角速度约束)
     */
    int nx = 0; // 状态维度
    int nu = 4; // 控制维度
    // ========== 声明优化变量 ==========
    // 决策变量: x[0], u[0], x[1], u[1], ..., x[N-1], u[N-1], x[N]
    // 总维度: (N+1)*nx + N*nu
    MX X = MX::sym("X", nx, N_ + 1);
    MX U = MX::sym("U", nu, N_);

    // 参数
    MX X0 = MX::sym("X0", nx);     // 初始状态
    MX Xref = MX::sym("Xref", nx); // 参开状态（统一目标）

    // 代价函数
    MX J = 0; // 总代价

    // 将Eigen权重矩阵转为CasADi
    DM Q_dm = DM::zeros(nx, nx);
    DM R_dm = DM::zeros(nu, nu);
    DM Qf_dm = DM::zeros(nx, nx);

    for (int i = 0; i < nx; i++)
        for (int j = 0; j < nx; j++)
        {
            Q_dm(i, j) = Q_(i, j);
            Qf_dm(i, j) = Qf_(i, j);
        }

    for (int i = 0; i < nu; i++)
        for (int j = 0; j < nu; j++)
            R_dm(i, j) = R_(i, j);

    for(int k = 0; k < N_; k++) {
        MX x_k = X(Slice(), k);          // 第k步状态
        MX u_k = U(Slice(), k);          // 第k步控制
        MX dx  = x_k - Xref;             // 状态误差

        // 状态代价: (x-x_ref)^T * Q * (x-x_ref)
        J = J + MX::mtimes({dx.T(), Q_dm, dx});

        // 控制代价: u^T * R * u
        J = J + MX::mtimes({u_k.T(), R_dm, u_k});
    }

    // 终端代价
    MX dx_f = X(Slice(), N_) - Xref;
    J = J + MX::mtimes({dx_f.T(), Qf_dm, dx_f});

    // ========== 等式约束（动力学） ==========
    MX g_constraints = MX::vertcat({});  // 约束向量

    // 初始条件约束: x[0] = x0
    g_constraints = MX::vertcat({
        g_constraints,
        X(Slice(), 0) - X0
    });

    // 动力学约束: x[k+1] = F_rk4(x[k], u[k])
    for(int k = 0; k < N_; k++) {
        MX x_k    = X(Slice(), k);
        MX u_k    = U(Slice(), k);
        MX x_next = F_rk4_({x_k, u_k})[0];  // RK4预测

        g_constraints = MX::vertcat({
            g_constraints,
            X(Slice(), k+1) - x_next
        });
    }
    // 等式约束总数: nx + N*nx

    // ========== 整理决策变量 ==========
    // 将X和U拼成一个向量
    MX opt_vars = MX::vertcat({
        MX::reshape(X, -1, 1),  // (N+1)*nx 个变量
        MX::reshape(U, -1, 1)   // N*nu 个变量
    });

    // ========== 构建NLP ==========
    MXDict nlp = {
        {"x", opt_vars},           // 决策变量
        {"p", MX::vertcat({X0, Xref})},  // 参数：初始状态+参考
        {"f", J},                  // 代价函数
        {"g", g_constraints}       // 约束
    };

    // ========== 求解器选项 ==========
    Dict opts;
    opts["ipopt.print_level"]         = 0;  // 不打印IPOPT迭代
    opts["ipopt.max_iter"]            = 100; // 最大迭代次数
    opts["ipopt.tol"]                 = 1e-4; // 收敛精度
    opts["ipopt.acceptable_tol"]      = 1e-3; // 可接受精度
    opts["ipopt.warm_start_init_point"] = "yes"; // 热启动
    opts["print_time"]                = 0;  // 不打印时间
    opts["ipopt.linear_solver"]       = "mumps"; // 线性求解器

    // ========== 创建求解器 ==========
    solver_ = nlpsol("nmpc_solver", "ipopt", nlp, opts);

    solver_initialized_ = true;
    ROS_INFO("NMPC NLP solver built successfully.");
    ROS_INFO("Decision variables: %d", (N_+1)*nx + N_*nu);
    ROS_INFO("Constraints: %d", nx + (N_+1)*nx);
}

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
    if(!solver_initialized_) {
        ROS_ERROR("Solver not initialized!");
        return;
    }

    int nx = 9;
    int nu = 4;

    // ========== 构造当前状态向量 ==========
    std::vector<double> x0(nx);
    for(int i = 0; i < 3; i++) x0[i]   = current_pos(i);
    for(int i = 0; i < 3; i++) x0[3+i] = current_vel(i);
    for(int i = 0; i < 3; i++) x0[6+i] = current_euler(i);

    // ========== 构造参考状态 ==========
    std::vector<double> x_ref(nx, 0.0);
    for(int i = 0; i < 3; i++) x_ref[i]   = target_pos(i);
    for(int i = 0; i < 3; i++) x_ref[3+i] = target_vel(i);
    // 姿态参考 = 0 (水平悬停)

    // ========== 设置参数 ==========
    std::vector<double> params;
    params.insert(params.end(), x0.begin(),    x0.end());     // X0
    params.insert(params.end(), x_ref.begin(), x_ref.end());  // Xref

    // ========== 构造约束边界 ==========
    // 等式约束: g = 0
    int n_eq = nx + (N_+1) * nx;  // 初始条件 + 动力学

    std::vector<double> lbg(n_eq, 0.0);  // 下界 = 0
    std::vector<double> ubg(n_eq, 0.0);  // 上界 = 0
    // 等式约束：下界 = 上界 = 0

    // ========== 构造决策变量边界 ==========
    int n_vars = (N_+1)*nx + N_*nu;
    std::vector<double> lbx(n_vars, -1e10);  // 状态无约束
    std::vector<double> ubx(n_vars,  1e10);

    // 控制变量约束
    int u_offset = (N_+1) * nx;  // 控制变量在决策变量中的起始位置
    for(int k = 0; k < N_; k++) {
        int base = u_offset + k * nu;

        // 推力约束
        lbx[base + 0] = T_min_;
        ubx[base + 0] = T_max_;

        // 角速度约束
        lbx[base + 1] = -omega_max_;  ubx[base + 1] = omega_max_;
        lbx[base + 2] = -omega_max_;  ubx[base + 2] = omega_max_;
        lbx[base + 3] = -omega_max_;  ubx[base + 3] = omega_max_;
    }

    // ========== 初始猜测（热启动）==========
    std::vector<double> x0_guess(n_vars, 0.0);

    // 状态初始猜测：当前状态向前填充
    for(int k = 0; k <= N_; k++) {
        for(int i = 0; i < nx; i++) {
            x0_guess[k*nx + i] = x0[i];
        }
    }

    // 控制初始猜测：使用上一次的解（热启动）
    for(int k = 0; k < N_; k++) {
        for(int j = 0; j < nu; j++) {
            x0_guess[u_offset + k*nu + j] = u_prev_[k*nu + j];
        }
    }

    // ========== 调用求解器 ==========
    DMDict solver_input = {
        {"x0",  x0_guess},
        {"p",   params},
        {"lbx", lbx},
        {"ubx", ubx},
        {"lbg", lbg},
        {"ubg", ubg}
    };

    ros::Time t_start = ros::Time::now();

    DMDict solution = solver_(solver_input);

    double solve_time = (ros::Time::now() - t_start).toSec() * 1000;

    // ========== 检查求解状态 ==========
    std::string solver_status = solver_.stats()["return_status"].get_str();
    bool success = (solver_status == "Solve_Succeeded" ||
                    solver_status == "Solved_To_Acceptable_Level");

    if(!success) {
        ROS_WARN("NMPC solver status: %s", solver_status.c_str());
        ROS_WARN("Using previous control input as fallback");

        // 降级处理：使用上次的控制输入
        thrust_output      = u_prev_[0];
        angular_vel_output << u_prev_[1], u_prev_[2], u_prev_[3];
        return;
    }

    // ========== 提取最优控制 ==========
    std::vector<double> opt_vars = std::vector<double>(solution["x"]);

    // 第一步控制在：opt_vars[u_offset + 0 : u_offset + nu]
    thrust_output       = opt_vars[u_offset + 0];
    angular_vel_output(0) = opt_vars[u_offset + 1];
    angular_vel_output(1) = opt_vars[u_offset + 2];
    angular_vel_output(2) = opt_vars[u_offset + 3];

    // ========== 更新热启动序列（位移补充）==========
    // 丢弃第一步，把后面的向前移动，最后一步复制
    for(int k = 0; k < N_-1; k++) {
        for(int j = 0; j < nu; j++) {
            u_prev_[k*nu + j] = opt_vars[u_offset + (k+1)*nu + j];
        }
    }
    // 最后一步保持不变
    for(int j = 0; j < nu; j++) {
        u_prev_[(N_-1)*nu + j] = opt_vars[u_offset + (N_-1)*nu + j];
    }

    // ========== 调试输出 ==========
    static int count = 0;
    if(count++ % 10 == 0) {
        Vector3d pos_err = target_pos - current_pos;

        ROS_INFO("=== NMPC [%.1fms] Status: %s ===",
                 solve_time, solver_status.c_str());
        ROS_INFO("  Thrust: %.2f N", thrust_output);
        ROS_INFO("  AngVel: [%.2f, %.2f, %.2f] rad/s",
                 angular_vel_output(0),
                 angular_vel_output(1),
                 angular_vel_output(2));
        ROS_INFO("  PosErr: %.3f m", pos_err.norm());
    }
}


// 欧拉角旋转矩阵
Matrix3d MPCController::eulerToRotationMatrix(const Vector3d &euler)
{
    double phi = euler(0);   // roll
    double theta = euler(1); // pitch
    double psi = euler(2);   // yaw

    double cp = cos(phi);
    double sp = sin(phi);
    double ct = cos(theta);
    double st = sin(theta);
    double cs = cos(psi);
    double ss = sin(psi);

    Matrix3d R;
    R << cs * ct, cs * st * sp - ss * cp, cs * st * cp + ss * sp,
        ss * ct, ss * st * sp + cs * cp, ss * st * cp - cs * sp,
        -st, ct * sp, ct * cp;

    return R;
}

// 角速度旋转矩阵
Matrix3d MPCController::getEulerRateMatrix(const Vector3d &euler)
{

    double phi = euler(0);   // roll
    double theta = euler(1); // pitch

    // 计算三角函数
    double cp = cos(phi);
    double sp = sin(phi);
    double ct = cos(theta);
    double tt = tan(theta); // tan(pitch) = sin/cos

    // 构造W矩阵
    Matrix3d W;
    W << 1, sp * tt, cp * tt, // φ̇ = ωx + ωy*sin(φ)tan(θ) + ωz*cos(φ)tan(θ)
        0, cp, -sp,           // θ̇ =      ωy*cos(φ)        - ωz*sin(φ)
        0, sp / ct, cp / ct;  // ψ̇ =      ωy*sin(φ)/cos(θ) + ωz*cos(φ)/cos(θ)

    // 推导来源: 欧拉角微分方程
    // 详见: 《刚体动力学》或 《机器人学》教材

    return W;
}

// 线性化动力学模型（在当前状态点）

// ========================================
// 状态预测（单步）
// ========================================
VectorXd MPCController::predictState(const VectorXd &x, const VectorXd &u)
{
    // 提取状态与控制输入
    Vector3d p = x.segment<3>(0);
    Vector3d v = x.segment<3>(3);
    Vector3d euler = x.segment<3>(6);
    double T = u(0);
    Vector3d omega = u.segment<3>(1);

    // 定义动力学导数函数 (dx/dt)
    auto dynamics = [&](const VectorXd &x, const VectorXd &u) -> VectorXd
    {
        Vector3d p = x.segment<3>(0);
        Vector3d v = x.segment<3>(3);
        Vector3d euler = x.segment<3>(6);

        // 1. 计算旋转矩阵
        Matrix3d R = eulerToRotationMatrix(euler);

        // 2. 计算推力加速度 (世界坐标系)
        Vector3d thrust_acc = R * Vector3d(0, 0, T / mass_);

        // 3. 计算速度导数 (v̇ = 推力加速度 - 重力 - 阻力 + 扰动)
        Vector3d v_dot = thrust_acc - g_vec_ - A_drag_ * v + d_;

        // 4. 计算欧拉角导数 (euleṙ = W * ω)
        Matrix3d W = getEulerRateMatrix(euler);
        Vector3d euler_dot = W * omega;

        // 5. 构建状态导数 (9维)
        VectorXd dxdt(9);
        dxdt << v, v_dot, euler_dot;
        return dxdt;
    };

    // RK4 积分 (四阶龙格-库塔法)
    // 步长: dt_
    double dt = dt_;

    // 1. 计算 k1
    VectorXd k1 = dynamics(x, u);

    // 2. 计算 k2 (中间点1)
    VectorXd x_mid1 = x + k1 * (dt / 2.0);
    VectorXd k2 = dynamics(x_mid1, u);

    // 3. 计算 k3 (中间点2)
    VectorXd x_mid2 = x + k2 * (dt / 2.0);
    VectorXd k3 = dynamics(x_mid2, u);

    // 4. 计算 k4
    VectorXd x_end = x + k3 * dt;
    VectorXd k4 = dynamics(x_end, u);

    // 5. 组合结果 (RK4公式)
    VectorXd x_next = x + (k1 + 2.0 * k2 + 2.0 * k3 + k4) * (dt / 6.0);

    return x_next;
}
