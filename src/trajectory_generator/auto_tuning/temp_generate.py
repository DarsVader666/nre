
from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
import casadi as ca
import numpy as np

# ... (复制你的export_quadrotor_model函数) ...

def create_ocp_solver():
    ocp = AcadosOcp()
    ocp.model = export_quadrotor_model()
    
    nx = 9
    nu = 4
    ny = nx + nu
    ny_e = nx
    
    N_horizon = 20
    Tf = 0.8
    
    ocp.dims.N = N_horizon
    ocp.solver_options.tf = Tf
    
    # 使用优化后的参数
    Q_mat = np.diag([
        200, 200, 200,
        200, 200, 266.0,
        1.0, 1.0, 0.5
    ])
    
    R_mat = np.diag([
        2,
        20,
        20,
        6.6000000000000005
    ])
    
    Qe_mat = 2.0 * Q_mat
    
    # ... (其余代码保持不变) ...
    
    ocp.cost.cost_type = 'LINEAR_LS'
    ocp.cost.W = np.block([
        [Q_mat, np.zeros((nx, nu))],
        [np.zeros((nu, nx)), R_mat]
    ])
    
    ocp.cost.Vx = np.zeros((ny, nx))
    ocp.cost.Vx[:nx, :nx] = np.eye(nx)
    ocp.cost.Vu = np.zeros((ny, nu))
    ocp.cost.Vu[nx:, :nu] = np.eye(nu)
    ocp.cost.yref = np.zeros(ny)
    
    ocp.cost.cost_type_e = 'LINEAR_LS'
    ocp.cost.W_e = Qe_mat
    ocp.cost.Vx_e = np.eye(nx)
    ocp.cost.yref_e = np.zeros(ny_e)
    
    mass = 1.5
    g = 9.81
    hover_thrust = mass * g
    T_max = hover_thrust * 2.0
    T_min = hover_thrust * 0.2
    omega_max = 1.0
    
    ocp.constraints.lbu = np.array([T_min, -omega_max, -omega_max, -omega_max])
    ocp.constraints.ubu = np.array([T_max, omega_max, omega_max, omega_max])
    ocp.constraints.idxbu = np.array([0, 1, 2, 3])
    ocp.constraints.x0 = np.zeros(nx)
    
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    ocp.solver_options.qp_solver_cond_N = N_horizon
    ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    ocp.solver_options.integrator_type = 'ERK'
    ocp.solver_options.sim_method_num_stages = 4
    ocp.solver_options.sim_method_num_steps = 3
    ocp.solver_options.nlp_solver_type = 'SQP_RTI'
    ocp.solver_options.nlp_solver_max_iter = 1
    ocp.solver_options.qp_solver_iter_max = 50
    ocp.solver_options.print_level = 0
    
    ocp.code_export_directory = 'c_generated_code'
    
    solver = AcadosOcpSolver(ocp, json_file='acados_ocp_nmpc.json')
    return solver

if __name__ == '__main__':
    solver = create_ocp_solver()
    print("Code generated successfully")
