#!/usr/bin/env python3
"""
快速调参脚本 - 网格搜索版本
适合快速找到大致范围
"""

import numpy as np
import itertools
from tune_nmpc import NMPCTuner

class QuickTuner(NMPCTuner):
    def __init__(self):
        super().__init__(n_trials=0, results_dir="quick_tuning_results")
        
        # 定义参数网格
        self.param_grid = {
            'Q_pos': [200, 400, 600],
            'Q_vel': [100, 150, 200],
            'R_thrust': [1, 2, 5],
            'R_omega': [20, 30, 40],
            'N_horizon': [15, 20, 25],
            'Tf': [0.6, 0.8, 1.0]
        }
    
    def run_grid_search(self):
        """网格搜索"""
        # 生成所有组合
        keys = list(self.param_grid.keys())
        values = list(self.param_grid.values())
        
        combinations = list(itertools.product(*values))
        total = len(combinations)
        
        print(f"总共 {total} 种组合")
        
        results = []
        
        for i, combo in enumerate(combinations):
            params = dict(zip(keys, combo))
            
            print(f"\n测试 {i+1}/{total}")
            print(f"参数: {params}")
            
            # 运行测试
            error = self._test_params(params, i)
            
            results.append((params, error))
            
            if error < self.best_error:
                self.best_error = error
                self.best_params = params.copy()
                self._save_best_params()
        
        # 排序结果
        results.sort(key=lambda x: x[1])
        
        print("\n" + "="*60)
        print("Top 5 参数组合:")
        for i, (params, error) in enumerate(results[:5]):
            print(f"\n{i+1}. 误差: {error:.4f} m")
            print(f"   参数: {params}")
        print("="*60)
    
    def _test_params(self, params, trial_num):
        """测试单组参数"""
        # 与objective函数类似
        if not self._generate_nmpc_code(params, trial_num):
            return 1000.0
        
        if not self._compile_code():
            return 1000.0
        
        error_log = f"{self.results_dir}/trial_{trial_num:03d}/error_log.txt"
        
        if not self._run_simulation(error_log):
            return 1000.0
        
        avg_error, _ = self._parse_results(error_log)
        
        return avg_error if avg_error else 1000.0


if __name__ == "__main__":
    tuner = QuickTuner()
    tuner.run_grid_search()