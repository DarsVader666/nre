import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_dir = get_package_share_directory('trajectory_generator')
    log_dir = os.path.expanduser('~/ros2_ws/logs')
    os.makedirs(log_dir, exist_ok=True)
    default_bag = os.path.join(
        log_dir,
        f'nmpc_gazebo_gui_{datetime.now().strftime("%Y%m%d_%H%M%S")}',
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_dir, 'launch', 'nmpc_gazebo.launch.py')
        ),
        launch_arguments={
            'px4_dir': LaunchConfiguration('px4_dir'),
            'fcu_url': LaunchConfiguration('fcu_url'),
            'odometry_topic': LaunchConfiguration('odometry_topic'),
            'waypoints_file': LaunchConfiguration('waypoints_file'),
            'record': LaunchConfiguration('record'),
            'bag_output': LaunchConfiguration('bag_output'),
            'speed_factor': '1',
            'headless': 'false',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'px4_dir',
            default_value=os.path.expanduser('~/PX4-Autopilot'),
        ),
        DeclareLaunchArgument(
            'fcu_url',
            default_value='udp://:14540@127.0.0.1:14557',
        ),
        DeclareLaunchArgument(
            'odometry_topic',
            default_value='/mavros/local_position/odom',
        ),
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=os.path.join(package_dir, 'config', 'config.yaml'),
        ),
        DeclareLaunchArgument('record', default_value='true'),
        DeclareLaunchArgument('bag_output', default_value=default_bag),
        simulation,
    ])
