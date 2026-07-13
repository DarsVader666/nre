#!/usr/bin/env python3
"""
Acados code generator for quadrotor NMPC
生成C代码供C++调用
"""

from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
import casadi as ca
import numpy as np
import os

def export_quadrotor_model() -> AcadosModel:
    """
    定义四旋翼动力学模型
    状态: x = [px, py, pz, vx, vy, vz, roll, pitch, yaw]
    控制: u = [T, wx, wy, wz]
    """
    model_name = 'quadrotor_nmpc'
    
    # ========== 1. 定义符号变量 ==========
    # 状态量
    p = ca.SX.sym('p', 3)      # 位置 [px, py, pz]
    v = ca.SX.sym('v', 3)      # 速度 [vx, vy, vz]
    euler = ca.SX.sym('euler', 3)  # 欧拉角 [roll, pitch, yaw]
    x = ca.vertcat(p, v, euler)    # 9维状态
    
    # 控制量
    u = ca.SX.sym('u', 4)      # [T, wx, wy, wz]
    T = u[0]
    omega = u[1:4]
    
    # ========== 2. 物理参数 ==========
    mass = 2.0
    g = 9.81
    # ========== 3. 动力学建模 ==========
    phi = euler[0]    # roll
    theta = euler[1]  # pitch  
    psi = euler[2]    # yaw
    
    # 旋转矩阵 R (ZYX顺序，与你的C++代码一致)
    cp = ca.cos(phi)
    sp = ca.sin(phi)
    ct = ca.cos(theta)
    st = ca.sin(theta)
    cs = ca.cos(psi)
    ss = ca.sin(psi)
    
    R = ca.vertcat(
        ca.horzcat(cs*ct, cs*st*sp - ss*cp, cs*st*cp + ss*sp),
        ca.horzcat(ss*ct, ss*st*sp + cs*cp, ss*st*cp - cs*sp),
        ca.horzcat(-st,   ct*sp,            ct*cp)
    )
    
    # 推力加速度 (机体z轴 -> 世界坐标系)
    thrust_body = ca.vertcat(0, 0, T/mass)
    thrust_world = ca.mtimes(R, thrust_body)
    
    # 速度导数: v_dot = R*[0,0,T/m] - g
    g_vec = ca.vertcat(0, 0, -g)
    v_dot = thrust_world + g_vec
    
    # 欧拉角速度转换矩阵 W
    tt = ca.tan(theta)
    W = ca.vertcat(
        ca.horzcat(1, sp*tt, cp*tt),
        ca.horzcat(0, cp,    -sp),
        ca.horzcat(0, sp/ct, cp/ct)
    )
    
    euler_dot = ca.mtimes(W, omega)
    
    # 完整状态导数
    p_dot = v
    x_dot = ca.vertcat(p_dot, v_dot, euler_dot)
    
    # ========== 4. 创建acados模型 ==========
    x_dot_sym = ca.SX.sym('x_dot', 9)
    
    # 显式形式: x_dot = f(x, u)
    f_expl = x_dot
    
    # 隐式形式: x_dot - f(x, u) = 0
    f_impl = x_dot_sym - f_expl
    
    model = AcadosModel()
    model.f_impl_expr = f_impl
    model.f_expl_expr = f_expl
    model.x = x
    model.xdot = x_dot_sym
    model.u = u
    model.name = model_name
    
    return model


def create_ocp_solver():
    """创建OCP求解器并生成C代码"""
    
    # ========== 1. 创建OCP ==========
    ocp = AcadosOcp()
    ocp.model = export_quadrotor_model()
    
    # 维度
    nx = ocp.model.x.size()[0]  # 9
    nu = ocp.model.u.size()[0]  # 4
    ny = nx + nu                # 13 (中间步的代价维度)
    ny_e = nx                   # 9  (终端步的代价维度)
    
    # ========== 2. 时间域设置 ==========
    N_horizon = 20
    Tf = 0.8  # 预测时域4秒
    
    ocp.dims.N = N_horizon
    ocp.solver_options.tf = Tf
    
    # ========== 3. 代价函数（线性最小二乘）==========00
    # 权重矩阵
    # Q_mat = np.diag([10.0,10.0,35.0,  # 位置权重
    #                  8, 7.0,  13.0,   # 速度权重
    #                  1,  1,  1])  # 姿态权重
    
    # R_mat = np.diag([1.2,   # 推力权重
    #                  12,  # roll rate权重
    #                  12,  # pitch rate权重
    #                  1.3])  # yaw rate权重
    
    # Qe_mat = 2.0 * Q_mat  # 终端权重

    Q_mat = np.diag([20.0, 20.0, 100.0,  # 位置权重
                     15.0, 15.0, 17.0,   # 速度权重
                     5.0, 5.0, 1.0])     # 姿态权重
    
    R_mat = np.diag([1.2,   # 推力权重
                     15.0,  # roll rate权重
                     15.0,  # pitch rate权重
                     5.0])  # yaw rate权重
    
    Qe_mat = 2.0 * Q_mat  # 终端权重
    
    # 中间步代价: ||y - yref||_W^2
    # y = [x; u] (13维)
    # W = diag(Q, R)
    ocp.cost.cost_type = 'LINEAR_LS'
    ocp.cost.W = np.block([
        [Q_mat, np.zeros((nx, nu))],
        [np.zeros((nu, nx)), R_mat]
    ])
    
    # Vx和Vu定义了如何从x和u构造y
    # y = Vx * x + Vu * u
    ocp.cost.Vx = np.zeros((ny, nx))
    ocp.cost.Vx[:nx, :nx] = np.eye(nx)
    
    ocp.cost.Vu = np.zeros((ny, nu))
    ocp.cost.Vu[nx:, :nu] = np.eye(nu)
    
    # 初始参考（稍后在C++中动态修改）
    ocp.cost.yref = np.zeros(ny)
    
    # 终端步代价
    ocp.cost.cost_type_e = 'LINEAR_LS'
    ocp.cost.W_e = Qe_mat
    ocp.cost.Vx_e = np.eye(nx)
    ocp.cost.yref_e = np.zeros(ny_e)
    
    # ========== 4. 约束 ==========
    # 推力约束
    mass = 2.0
    T_max = mass*9.81/0.7
    T_min = T_max*0.1     # 2.08N (10%推力，防止死区)
    
    # 角速度约束
    omega_max = 0.05  # rad/s
    
    ocp.constraints.lbu = np.array([T_min, -omega_max, -omega_max, -omega_max])
    ocp.constraints.ubu = np.array([T_max,  omega_max,  omega_max,  omega_max])
    ocp.constraints.idxbu = np.array([0, 1, 2, 3])
    
    # 初始状态约束（稍后在C++中设置）
    ocp.constraints.x0 = np.zeros(nx)
    
    # ========== 5. 求解器选项（关键！）==========
    # QP求解器：HPIPM (最快)
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    ocp.solver_options.qp_solver_cond_N = N_horizon
    
    # Hessian近似：Gauss-Newton (不需要二阶导数)
    ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    
    # 积分器：ERK4 (4阶Runge-Kutta)
    ocp.solver_options.integrator_type = 'ERK'
    ocp.solver_options.sim_method_num_stages = 4
    ocp.solver_options.sim_method_num_steps = 5
    
    # NLP求解器：SQP_RTI (Real-Time Iteration，只做1次迭代！)
    ocp.solver_options.nlp_solver_type = 'SQP_RTI'
    ocp.solver_options.nlp_solver_max_iter = 1
    
    # 其他选项
    ocp.solver_options.qp_solver_iter_max = 100
    ocp.solver_options.print_level = 0
    ocp.solver_options.nlp_solver_tol_stat = 1e-9
    ocp.solver_options.nlp_solver_tol_eq = 1e-9
    ocp.solver_options.nlp_solver_tol_ineq = 1e-9
    
    # ========== 6. 生成C代码 ==========
    # 设置代码生成路径
    code_export_directory = 'c_generated_code'
    
    ocp.code_export_diarectory = code_export_directory
    
    print("=" * 60)
    print("Generating acados C code...")
    print(f"Model: {ocp.model.name}")
    print(f"Horizon: {N_horizon}, Tf: {Tf}s")
    print(f"NLP solver: SQP_RTI (1 iteration)")
    print(f"QP solver: HPIPM")
    print(f"Export directory: {code_export_directory}")
    print("=" * 60)
    
    # 创建求解器（这会自动生成C代码）
    solver = AcadosOcpSolver(ocp, json_file='acados_ocp_nmpc.json')
    
    print("\n✓ Code generation successful!")
    print(f"✓ Generated files in: {code_export_directory}/")
    print(f"✓ Main header: {ocp.model.name}_acados_solver.h")
    print("\nNext steps:")
    print("1. Copy c_generated_code/ to your ROS workspace")
    print("2. Update CMakeLists.txt to link acados")
    print("3. Include the header in your C++ code")
    print("=" * 60)
    
    return solver


if __name__ == '__main__':
    solver = create_ocp_solver()
