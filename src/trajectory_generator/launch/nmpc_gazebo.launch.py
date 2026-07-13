import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('trajectory_generator')

    px4_dir = LaunchConfiguration('px4_dir')
    odometry_topic = LaunchConfiguration('odometry_topic')
    waypoints_file = LaunchConfiguration('waypoints_file')
    bag_output = LaunchConfiguration('bag_output')
    speed_factor = LaunchConfiguration('speed_factor')
    headless = LaunchConfiguration('headless')

    px4_models = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'models'])
    px4_worlds = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'worlds'])
    px4_plugins = PathJoinSubstitution([
        px4_dir, 'build', 'px4_sitl_default', 'src', 'modules', 'simulation', 'gz_plugins',
    ])
    server_config = PathJoinSubstitution([
        px4_dir, 'src', 'modules', 'simulation', 'gz_bridge', 'server.config',
    ])
    fast_mode = PythonExpression(["float('", speed_factor, "') > 1.0"])
    gz_environment = {
        'PX4_GZ_MODELS': px4_models,
        'PX4_GZ_WORLDS': px4_worlds,
        'PX4_GZ_PLUGINS': px4_plugins,
        'GZ_SIM_RESOURCE_PATH': px4_models,
        'GZ_SIM_SYSTEM_PLUGIN_PATH': px4_plugins,
        'GZ_SIM_SERVER_CONFIG_PATH': server_config,
    }

    fast_gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', os.path.join(package_dir, 'worlds', 'default_10x.sdf')],
        output='screen',
        additional_env=gz_environment,
        condition=IfCondition(fast_mode),
    )

    px4_sitl = ExecuteProcess(
        cmd=['make', '-C', px4_dir, 'px4_sitl', 'gz_x500'],
        output='screen',
        additional_env={
            **gz_environment,
            'PX4_GZ_STANDALONE': PythonExpression([
                "'1' if float('", speed_factor, "') > 1.0 else ''",
            ]),
            'HEADLESS': PythonExpression([
                "'1' if '", headless, "'.lower() == 'true' else ''",
            ]),
        },
    )

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                package_dir,
                'launch',
                'mavros_px4_no_home.launch.xml',
            ])
        ),
        launch_arguments={
            'fcu_url': LaunchConfiguration('fcu_url'),
            'gcs_url': '',
            'tgt_system': '1',
            'tgt_component': '1',
            'namespace': 'mavros',
        }.items(),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    controller = Node(
        package='trajectory_generator',
        executable='nmpc_gazebo_node',
        name='offboard_control',
        output='screen',
        parameters=[
            waypoints_file,
            {
                'odometry_topic': odometry_topic,
                'use_sim_time': True,
                'control_rate_hz': 100.0,
                'warmup_s': 2.0,
                'hover_thrust': 0.7284,
                'body_rate_limit': 0.2,
            },
        ],
    )

    recorder = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', bag_output,
            odometry_topic,
            '/mavros/state',
            '/mavros/setpoint_raw/attitude',
            '/mavros/imu/data',
            '/nmpc/reference',
            '/clock',
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('record')),
    )

    log_dir = os.path.join(os.path.expanduser('~/ros2_ws'), 'logs')
    os.makedirs(log_dir, exist_ok=True)
    default_bag = os.path.join(
        log_dir,
        f'nmpc_gazebo_{datetime.now().strftime("%Y%m%d_%H%M%S")}',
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
            'speed_factor',
            default_value='1.0',
            description='Use 1 for normal Gazebo or 10 for the dedicated 10x world.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='Run Gazebo server without the GUI.',
        ),
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=os.path.join(package_dir, 'config', 'config.yaml'),
        ),
        DeclareLaunchArgument(
            'record',
            default_value='true',
            description='Record Gazebo state and NMPC/MAVROS control topics.',
        ),
        DeclareLaunchArgument(
            'bag_output',
            default_value=default_bag,
            description='Output directory for rosbag2.',
        ),
        fast_gazebo,
        px4_sitl,
        clock_bridge,
        TimerAction(period=3.0, actions=[mavros]),
        TimerAction(period=6.0, actions=[controller, recorder]),
        LogInfo(msg=['Rosbag output: ', bag_output]),
    ])
