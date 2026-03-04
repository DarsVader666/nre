#!/usr/bin/env python3
"""
单次测试脚本 - 用于快速验证参数
"""

import yaml
import subprocess
import sys

def run_test(params_file="best_params.yaml"):
    """运行单次测试"""
    
    # 加载参数
    with open(params_file, "r") as f:
        data = yaml.safe_load(f)
        params = data['params']
    
    print("="*60)
    print("运行测试")
    print(f"参数: {params}")
    print("="*60)
    
    # 生成代码
    print("1. 生成NMPC代码...")
    # ... (与tune_nmpc.py中的_generate_nmpc_code类似)
    
    # 编译
    print("2. 编译代码...")
    result = subprocess.run(
        ["catkin", "build", "trajectory_generator"],
        cwd="~/catkin_ws"
    )
    
    if result.returncode != 0:
        print("❌ 编译失败")
        return
    
    # 运行
    print("3. 启动仿真...")
    subprocess.run([
        "roslaunch", "trajectory_generator", "your_launch_file.launch"
    ])

if __name__ == "__main__":
    params_file = sys.argv[1] if len(sys.argv) > 1 else "best_params.yaml"
    run_test(params_file)