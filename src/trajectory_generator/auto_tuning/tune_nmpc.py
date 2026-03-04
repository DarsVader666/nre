#!/usr/bin/env python3
"""
NMPC自动调参脚本 - 使用贝叶斯优化
优化目标：最小化位置误差
"""

import optuna
import subprocess
import os
import yaml
import numpy as np
import matplotlib.pyplot as plt
from datetime import datetime
import shutil
import re

class NMPCTuner:
    def __init__(self, 
                 n_trials=50,
                 results_dir="tuning_results"):
        """
        参数:
            n_trials: 优化迭代次数
            results_dir: 结果保存目录
        """
        self.n_trials = n_trials
        self.results_dir = results_dir
        self.best_error = float('inf')
        self.best_params = None
        
        # 创建结果目录
        os.makedirs(results_dir, exist_ok=True)
        
        print("=" * 60)
        print("NMPC自动调参系统启动")
        print(f"优化次数: {n_trials}")
        print(f"结果目录: {results_dir}")
        print("=" * 60)
    
    def objective(self, trial):
        """
        优化目标函数
        返回：平均位置误差（越小越好）
        """
        # ========== 1. 采样参数 ==========
        params = {
            'Q_pos': trial.suggest_float('Q_pos', 100.0, 800.0, step=50.0),
            'Q_vel': trial.suggest_float('Q_vel', 50.0, 300.0, step=25.0),
            'R_thrust': trial.suggest_float('R_thrust', 0.5, 10.0, step=0.5),
            'R_omega': trial.suggest_float('R_omega', 10.0, 50.0, step=5.0),
            'N_horizon': trial.suggest_int('N_horizon', 10, 30, step=5),
            'Tf': trial.suggest_float('Tf', 0.5, 1.5, step=0.1),
        }
        
        print(f"\n{'='*60}")
        print(f"Trial {trial.number + 1}/{self.n_trials}")
        print(f"参数: {params}")
        print(f"{'='*60}")
        
        # ========== 2. 生成NMPC代码 ==========
        if not self._generate_nmpc_code(params, trial.number):
            print("❌ NMPC代码生成失败")
            return 1000.0  # 返回很大的误差
        
        # ========== 3. 编译代码 ==========
        if not self._compile_code():
            print("❌ 编译失败")
            return 1000.0
        
        # ========== 4. 运行仿真 ==========
        error_log_path = os.path.join(
            self.results_dir, 
            f"trial_{trial.number:03d}", 
            "error_log.txt"
        )
        
        if not self._run_simulation(error_log_path):
            print("❌ 仿真运行失败")
            return 1000.0
        
        # ========== 5. 解析结果 ==========
        avg_error, max_error = self._parse_results(error_log_path)
        
        if avg_error is None:
            print("❌ 结果解析失败")
            return 1000.0
        
        print(f"✓ 平均误差: {avg_error:.4f} m")
        print(f"✓ 最大误差: {max_error:.4f} m")
        
        # ========== 6. 保存最佳参数 ==========
        if avg_error < self.best_error:
            self.best_error = avg_error
            self.best_params = params.copy()
            self._save_best_params()
            print(f"🎉 发现更好的参数！误差: {avg_error:.4f} m")
        
        return avg_error
    
    def _generate_nmpc_code(self, params, trial_num):
        """生成NMPC C代码"""
        try:
            # 创建临时Python文件
            temp_script = f"""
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
    
    N_horizon = {params['N_horizon']}
    Tf = {params['Tf']}
    
    ocp.dims.N = N_horizon
    ocp.solver_options.tf = Tf
    
    # 使用优化后的参数
    Q_mat = np.diag([
        {params['Q_pos']}, {params['Q_pos']}, {params['Q_pos']},
        {params['Q_vel']}, {params['Q_vel']}, {params['Q_vel']*1.33},
        1.0, 1.0, 0.5
    ])
    
    R_mat = np.diag([
        {params['R_thrust']},
        {params['R_omega']},
        {params['R_omega']},
        {params['R_omega']*0.33}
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
"""
            
            # 保存并执行
            with open("temp_generate.py", "w") as f:
                f.write(temp_script)
            
            result = subprocess.run(
                ["python3", "temp_generate.py"],
                capture_output=True,
                timeout=60
            )
            
            if result.returncode == 0:
                # 保存参数
                trial_dir = os.path.join(self.results_dir, f"trial_{trial_num:03d}")
                os.makedirs(trial_dir, exist_ok=True)
                
                with open(os.path.join(trial_dir, "params.yaml"), "w") as f:
                    yaml.dump(params, f)
                
                return True
            else:
                print(f"生成错误: {result.stderr.decode()}")
                return False
                
        except Exception as e:
            print(f"生成异常: {e}")
            return False
    
    def _compile_code(self):
        """编译ROS包"""
        try:
            result = subprocess.run(
                ["catkin", "build", "trajectory_generator"],
                capture_output=True,
                timeout=120,
                cwd=os.path.expanduser("~/catkin_ws")
            )
            return result.returncode == 0
        except Exception as e:
            print(f"编译异常: {e}")
            return False
    
    def _run_simulation(self, error_log_path):
        """运行仿真并记录误差"""
        try:
            # 启动仿真
            process = subprocess.Popen(
                ["roslaunch", "trajectory_generator", "your_launch_file.launch"],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True
            )
            
            # 收集位置误差
            errors = []
            
            for line in process.stdout:
                # 解析 "PosErr: [x,y,z] = total m" 这一行
                match = re.search(r'PosErr:.*?=\s*(\d+\.\d+)\s*m', line)
                if match:
                    error = float(match.group(1))
                    errors.append(error)
            
            process.wait(timeout=120)
            
            # 保存误差日志
            os.makedirs(os.path.dirname(error_log_path), exist_ok=True)
            with open(error_log_path, "w") as f:
                f.write("\n".join(map(str, errors)))
            
            return len(errors) > 0
            
        except Exception as e:
            print(f"仿真异常: {e}")
            return False
    
    def _parse_results(self, error_log_path):
        """解析误差日志"""
        try:
            with open(error_log_path, "r") as f:
                errors = [float(line.strip()) for line in f if line.strip()]
            
            if len(errors) == 0:
                return None, None
            
            avg_error = np.mean(errors)
            max_error = np.max(errors)
            
            return avg_error, max_error
            
        except Exception as e:
            print(f"解析异常: {e}")
            return None, None
    
    def _save_best_params(self):
        """保存最佳参数"""
        best_params_file = "best_params.yaml"
        
        data = {
            'best_error': float(self.best_error),
            'params': self.best_params,
            'timestamp': datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        }
        
        with open(best_params_file, "w") as f:
            yaml.dump(data, f)
        
        print(f"✓ 最佳参数已保存到 {best_params_file}")
    
    def run(self):
        """运行优化"""
        study = optuna.create_study(
            direction='minimize',
            study_name='nmpc_tuning',
            storage=f'sqlite:///{self.results_dir}/optuna_study.db',
            load_if_exists=True
        )
        
        study.optimize(self.objective, n_trials=self.n_trials)
        
        print("\n" + "="*60)
        print("优化完成！")
        print(f"最佳误差: {study.best_value:.4f} m")
        print(f"最佳参数:")
        for key, value in study.best_params.items():
            print(f"  {key}: {value}")
        print("="*60)
        
        # 可视化
        self._plot_results(study)
    
    def _plot_results(self, study):
        """可视化优化结果"""
        fig, axes = plt.subplots(2, 2, figsize=(12, 10))
        
        # 1. 优化历史
        trials = study.trials
        values = [t.value for t in trials]
        
        axes[0, 0].plot(values, 'b-', alpha=0.6)
        axes[0, 0].plot(np.minimum.accumulate(values), 'r-', linewidth=2)
        axes[0, 0].set_xlabel('Trial')
        axes[0, 0].set_ylabel('Avg Position Error (m)')
        axes[0, 0].set_title('Optimization History')
        axes[0, 0].grid(True)
        axes[0, 0].legend(['Trial Value', 'Best So Far'])
        
        # 2. 参数重要性
        try:
            importance = optuna.importance.get_param_importances(study)
            params = list(importance.keys())
            values = list(importance.values())
            
            axes[0, 1].barh(params, values)
            axes[0, 1].set_xlabel('Importance')
            axes[0, 1].set_title('Parameter Importance')
            axes[0, 1].grid(True, axis='x')
        except:
            axes[0, 1].text(0.5, 0.5, 'Not enough data', 
                           ha='center', va='center')
        
        # 3. Q_pos vs Error
        q_pos_values = [t.params.get('Q_pos', 0) for t in trials]
        axes[1, 0].scatter(q_pos_values, values, alpha=0.6)
        axes[1, 0].set_xlabel('Q_pos')
        axes[1, 0].set_ylabel('Error (m)')
        axes[1, 0].set_title('Q_pos vs Error')
        axes[1, 0].grid(True)
        
        # 4. Q_vel vs Error
        q_vel_values = [t.params.get('Q_vel', 0) for t in trials]
        axes[1, 1].scatter(q_vel_values, values, alpha=0.6)
        axes[1, 1].set_xlabel('Q_vel')
        axes[1, 1].set_ylabel('Error (m)')
        axes[1, 1].set_title('Q_vel vs Error')
        axes[1, 1].grid(True)
        
        plt.tight_layout()
        plt.savefig(f'{self.results_dir}/optimization_results.png', dpi=150)
        print(f"✓ 可视化结果已保存到 {self.results_dir}/optimization_results.png")
        plt.show()


if __name__ == "__main__":
    tuner = NMPCTuner(n_trials=50)
    tuner.run()