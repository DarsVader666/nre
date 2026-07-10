from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import ipaddress
import os
import socket
import subprocess
from concurrent.futures import ThreadPoolExecutor, TimeoutError, as_completed
from datetime import datetime


XINGYING_TRACKER = 'yeshouxianbei'


def _tcp_open(host, port, timeout=0.12):
    try:
        with socket.create_connection((str(host), int(port)), timeout=timeout):
            return True
    except OSError:
        return False


def _resolve_host(host):
    try:
        ipaddress.ip_address(host)
        return host
    except ValueError:
        pass

    try:
        output = subprocess.check_output(['getent', 'ahostsv4', host], text=True, timeout=0.5)
    except (OSError, subprocess.SubprocessError):
        return None

    for line in output.splitlines():
        parts = line.split()
        if not parts:
            continue
        try:
            ipaddress.ip_address(parts[0])
            return parts[0]
        except ValueError:
            pass
    return None


def _dedupe(items):
    seen = set()
    result = []
    for item in items:
        if item and item not in seen:
            seen.add(item)
            result.append(item)
    return result


def _ip_neigh_candidates():
    try:
        output = subprocess.check_output(['ip', '-4', 'neigh', 'show'], text=True, timeout=1.0)
    except (OSError, subprocess.SubprocessError):
        return []

    candidates = []
    for line in output.splitlines():
        parts = line.split()
        if not parts:
            continue
        try:
            ipaddress.ip_address(parts[0])
            candidates.append(parts[0])
        except ValueError:
            pass
    return candidates


def _local_subnet_candidates():
    try:
        output = subprocess.check_output(
            ['ip', '-o', '-4', 'addr', 'show', 'scope', 'global'],
            text=True,
            timeout=1.0,
        )
    except (OSError, subprocess.SubprocessError):
        return []

    candidates = []
    for line in output.splitlines():
        parts = line.split()
        if 'inet' not in parts:
            continue
        addr = parts[parts.index('inet') + 1]
        try:
            iface = ipaddress.ip_interface(addr)
        except ValueError:
            continue

        octets = str(iface.ip).split('.')
        if len(octets) != 4:
            continue
        prefix = '.'.join(octets[:3])
        candidates.extend(f'{prefix}.{i}' for i in range(1, 255) if f'{prefix}.{i}' != str(iface.ip))
    return candidates


def _resolve_xingying_server(port):
    env_server = (
        os.environ.get('XINGYING_IP')
        or os.environ.get('XINGYING_SERVER')
        or os.environ.get('VRPN_SERVER')
    )
    if env_server:
        print(f'[planner.launch] Using configured Xingying/VRPN server: {env_server}:{port}')
        return env_server

    candidates = []
    env_candidates = os.environ.get('XINGYING_CANDIDATES', '')
    candidates.extend(item.strip() for item in env_candidates.split(',') if item.strip())
    candidates.extend(_ip_neigh_candidates())
    candidates = _dedupe(candidates)

    for candidate in candidates:
        ip = _resolve_host(candidate) or candidate
        if _tcp_open(ip, port, timeout=0.2):
            print(f'[planner.launch] Found Xingying VRPN server: {ip}:{port}')
            return ip

    if os.environ.get('XINGYING_SCAN_SUBNET', '1') != '0':
        subnet_candidates = _dedupe(_local_subnet_candidates())
        pool = ThreadPoolExecutor(max_workers=96)
        futures = {pool.submit(_tcp_open, ip, port): ip for ip in subnet_candidates}
        scan_timeout = float(os.environ.get('XINGYING_SCAN_TIMEOUT', '4.0'))
        try:
            for future in as_completed(futures, timeout=scan_timeout):
                ip = futures[future]
                if future.result():
                    print(f'[planner.launch] Found Xingying VRPN server by subnet scan: {ip}:{port}')
                    return ip
        except TimeoutError:
            print('[planner.launch] Xingying subnet scan timed out')
        finally:
            pool.shutdown(wait=False, cancel_futures=True)

    fallback = os.environ.get('XINGYING_FALLBACK_IP', 'localhost')
    print(f'[planner.launch] WARNING: Xingying VRPN server not found; using {fallback}:{port}')
    return fallback


def _launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('trajectory_generator')
    vrpn_pkg_dir = get_package_share_directory('vrpn_mocap')
    vrpn_config_file = os.path.join(vrpn_pkg_dir, 'config', 'client.yaml')

    xingying_server_arg = LaunchConfiguration('xingying_server').perform(context)
    xingying_port = int(LaunchConfiguration('xingying_port').perform(context))
    if xingying_server_arg.lower() == 'auto':
        xingying_server = _resolve_xingying_server(xingying_port)
    else:
        xingying_server = xingying_server_arg

    xingying_pose_topic = f'/vrpn_mocap/{XINGYING_TRACKER}/pose'
    xingying_twist_topic = f'/vrpn_mocap/{XINGYING_TRACKER}/twist'

    bag_base_path = '/home/d1c/ros2_ws/logs'
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    bag_name = f'mpc_test_{timestamp}'
    bag_full_path = os.path.join(bag_base_path, bag_name)

    mavros_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([pkg_dir, 'launch', 'mavros_px4_no_home.launch.xml'])
        ),
        launch_arguments={
            'fcu_url': LaunchConfiguration('fcu_url'),
            'gcs_url': LaunchConfiguration('gcs_url'),
            'tgt_system': LaunchConfiguration('tgt_system'),
            'tgt_component': LaunchConfiguration('tgt_component'),
            'log_output': LaunchConfiguration('log_output'),
            'fcu_protocol': LaunchConfiguration('fcu_protocol'),
            'namespace': LaunchConfiguration('mavros_namespace'),
        }.items(),
    )

    vrpn_client = Node(
        package='vrpn_mocap',
        executable='client_node',
        namespace='vrpn_mocap',
        name='vrpn_mocap_client_node',
        output='screen',
        parameters=[
            vrpn_config_file,
            {
                'server': xingying_server,
                'port': xingying_port,
                'frame_id': 'world',
                'update_freq': 100.0,
                'refresh_freq': 1.0,
                'use_vrpn_timestamps': False,
            },
        ],
        condition=IfCondition(LaunchConfiguration('start_vrpn')),
    )

    px4_dir = os.path.expanduser('~/PX4-Autopilot')
    px4_sitl = ExecuteProcess(
        cmd=['make', '-C', px4_dir, 'px4_sitl', 'gz_x500'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_sitl')),
    )

    rosbag_record = ExecuteProcess(
        cmd=[
            'ros2',
            'bag',
            'record',
            '-o',
            bag_full_path,
            '/real_trajectory',
            '/target_trajectory',
            '/uav_attitude',
            '/real_vel',
            '/target_vel',
            '/nmpc/thrust',
            '/nmpc/control_input',
            '/mavros/setpoint_raw/attitude',
            '/mavros/local_position/odom',
            xingying_pose_topic,
            xingying_twist_topic,
            '/xingying/pose_ned',
            '/xingying/vel_ned',
            '/mavros/vision_pose/pose',
            '/mavros/mocap/pose',
            '/mavros/vision_speed/speed_twist_cov',
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('record')),
    )

    xingying_transform_node = Node(
        package='trajectory_generator',
        executable='xingying_transform_node',
        name='xingying_transform_node',
        output='screen',
        parameters=[{
            'xingying_pose_topic': xingying_pose_topic,
            'xingying_twist_topic': xingying_twist_topic,
            'estimate_velocity_from_pose': True,
            'publish_visual_odometry': True,
            'publish_mavros_vision_pose': True,
            'publish_mavros_mocap_pose': True,
            'publish_mavros_vision_speed': True,
        }],
    )

    offboard_node = Node(
        package='trajectory_generator',
        executable='offboard_node',
        name='offboard_control',
        output='screen',
        parameters=[
            LaunchConfiguration('waypoints_file'),
            {
                'use_xingying': True,
                'require_xingying': True,
                'xingying_pose_topic': xingying_pose_topic,
                'xingying_twist_topic': xingying_twist_topic,
                'xingying_timeout_s': 0.5,
                'xingying_estimate_velocity_from_pose': True,
            },
        ],
    )

    return [
        mavros_launch,
        vrpn_client,
        px4_sitl,
        xingying_transform_node,
        offboard_node,
        rosbag_record,
        LogInfo(msg=f'ROS2 Bag will be saved as: {bag_name}'),
        LogInfo(msg=f'Xingying VRPN server: {xingying_server}:{xingying_port}'),
        LogInfo(msg=f'Xingying pose topic: {xingying_pose_topic}'),
    ]


def generate_launch_description():
    pkg_dir = get_package_share_directory('trajectory_generator')
    waypoints_file = os.path.join(pkg_dir, 'config', 'config.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=waypoints_file,
            description='Path to waypoints YAML file',
        ),
        DeclareLaunchArgument(
            'record',
            default_value='true',
            description='Record flight debug topics to rosbag.',
        ),
        DeclareLaunchArgument(
            'use_sitl',
            default_value='false',
            description='Start PX4 SITL Gazebo. Keep false for real flight.',
        ),
        DeclareLaunchArgument(
            'start_vrpn',
            default_value='true',
            description='Start vrpn_mocap client and auto-resolve Xingying server IP.',
        ),
        DeclareLaunchArgument(
            'xingying_server',
            default_value=os.environ.get('XINGYING_SERVER', os.environ.get('XINGYING_IP', 'auto')),
            description='Xingying/VRPN server IP or auto.',
        ),
        DeclareLaunchArgument(
            'xingying_port',
            default_value=os.environ.get('XINGYING_PORT', '3883'),
            description='Xingying/VRPN server port.',
        ),
        DeclareLaunchArgument(
            'fcu_url',
            default_value='/dev/ttyUSB0:921600',
            description='MAVROS FCU URL.',
        ),
        DeclareLaunchArgument(
            'gcs_url',
            default_value='',
            description='Optional MAVROS GCS URL.',
        ),
        DeclareLaunchArgument(
            'tgt_system',
            default_value='1',
            description='MAVROS target system id.',
        ),
        DeclareLaunchArgument(
            'tgt_component',
            default_value='1',
            description='MAVROS target component id.',
        ),
        DeclareLaunchArgument(
            'log_output',
            default_value='screen',
            description='MAVROS log output.',
        ),
        DeclareLaunchArgument(
            'fcu_protocol',
            default_value='v2.0',
            description='MAVROS FCU protocol.',
        ),
        DeclareLaunchArgument(
            'mavros_namespace',
            default_value='mavros',
            description='MAVROS namespace.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
