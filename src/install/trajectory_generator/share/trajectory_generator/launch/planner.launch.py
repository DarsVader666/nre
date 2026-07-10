from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取包路径
    pkg_dir = get_package_share_directory('trajectory_generator')
    
    # 参数文件路径
    waypoints_file = os.path.join(pkg_dir, 'config', 'config.yaml')
    
    return LaunchDescription([
        # 声明参数
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=waypoints_file,
            description='Path to waypoints YAML file'
        ),
        
        # OFFBOARD控制节点
        Node(
            package='trajectory_generator',
            executable='offboard_node',
            name='offboard_control',
            output='screen',
            parameters=[LaunchConfiguration('waypoints_file')],
            remappings=[
                ('/mavros/state', '/mavros/state'),
                ('/mavros/local_position/pose', '/mavros/local_position/pose'),
            ]
        ),
        
        # RViz可视化（可选）
        # Node(
        #     package='rviz2',
        #     executable='rviz2',
        #     name='rviz2',
        #     arguments=['-d', os.path.join(pkg_dir, 'rviz', 'trajectory.rviz')],
        #     condition=LaunchConfiguration('use_rviz', default='false')
        # ),
    ])