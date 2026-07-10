from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import ipaddress
import os
import socket
import subprocess
from concurrent.futures import ThreadPoolExecutor, TimeoutError, as_completed
from datetime import datetime


def _tcp_open(host, port, timeout=0.12):
    try:
        with socket.create_connection((str(host), int(port)), timeout=timeout):
            return True
    except OSError:
        return False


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


def _resolve_server(port):
    env_server = (
        os.environ.get('XINGYING_IP')
        or os.environ.get('XINGYING_SERVER')
        or os.environ.get('VRPN_SERVER')
    )
    if env_server:
        print(f'[xingying_bag.launch] Using configured VRPN server: {env_server}:{port}')
        return env_server

    candidates = []
    env_candidates = os.environ.get('XINGYING_CANDIDATES', '')
    candidates.extend(item.strip() for item in env_candidates.split(',') if item.strip())
    candidates.extend(_ip_neigh_candidates())

    for candidate in _dedupe(candidates):
        if _tcp_open(candidate, port, timeout=0.2):
            print(f'[xingying_bag.launch] Found VRPN server: {candidate}:{port}')
            return candidate

    if os.environ.get('XINGYING_SCAN_SUBNET', '1') != '0':
        pool = ThreadPoolExecutor(max_workers=96)
        futures = {pool.submit(_tcp_open, ip, port): ip for ip in _dedupe(_local_subnet_candidates())}
        scan_timeout = float(os.environ.get('XINGYING_SCAN_TIMEOUT', '4.0'))
        try:
            for future in as_completed(futures, timeout=scan_timeout):
                ip = futures[future]
                if future.result():
                    print(f'[xingying_bag.launch] Found VRPN server by subnet scan: {ip}:{port}')
                    return ip
        except TimeoutError:
            print('[xingying_bag.launch] VRPN subnet scan timed out')
        finally:
            pool.shutdown(wait=False, cancel_futures=True)

    fallback = os.environ.get('XINGYING_FALLBACK_IP', 'localhost')
    print(f'[xingying_bag.launch] WARNING: VRPN server not found; using {fallback}:{port}')
    return fallback


def _launch_setup(context, *args, **kwargs):
    vrpn_pkg_dir = get_package_share_directory('vrpn_mocap')
    vrpn_config_file = os.path.join(vrpn_pkg_dir, 'config', 'client.yaml')

    rigid_body = LaunchConfiguration('rigid_body').perform(context)
    pose_topic = f'/vrpn_mocap/{rigid_body}/pose'
    twist_topic = f'/vrpn_mocap/{rigid_body}/twist'

    port = int(LaunchConfiguration('xingying_port').perform(context))
    server_arg = LaunchConfiguration('xingying_server').perform(context)
    server = _resolve_server(port) if server_arg.lower() == 'auto' else server_arg

    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    bag_name = f'xingying_test_{timestamp}'
    bag_path = os.path.join('/home/d1c/ros2_ws/logs', bag_name)

    vrpn_client = Node(
        package='vrpn_mocap',
        executable='client_node',
        namespace='vrpn_mocap',
        name='vrpn_mocap_client_node',
        output='screen',
        parameters=[
            vrpn_config_file,
            {
                'server': server,
                'port': port,
                'frame_id': 'world',
                'update_freq': 100.0,
                'refresh_freq': 1.0,
                'use_vrpn_timestamps': False,
            },
        ],
        condition=IfCondition(LaunchConfiguration('start_vrpn')),
    )

    transform_node = Node(
        package='trajectory_generator',
        executable='xingying_transform_node',
        name='xingying_transform_node',
        output='screen',
        parameters=[{
            'xingying_pose_topic': pose_topic,
            'xingying_twist_topic': twist_topic,
            'estimate_velocity_from_pose': True,
            'publish_mavros_vision_pose': True,
            'publish_mavros_mocap_pose': True,
            'publish_mavros_vision_speed': True,
        }],
    )

    recorder = ExecuteProcess(
        cmd=[
            'ros2',
            'bag',
            'record',
            '-o',
            bag_path,
            pose_topic,
            twist_topic,
            '/xingying/pose_ned',
            '/xingying/vel_ned',
            '/real_trajectory',
            '/real_vel',
            '/mavros/vision_pose/pose',
            '/mavros/mocap/pose',
            '/mavros/vision_speed/speed_twist_cov',
            '/fmu/in/vehicle_visual_odometry',
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('record')),
    )

    return [
        vrpn_client,
        transform_node,
        recorder,
        LogInfo(msg=f'Xingying bag path: {bag_path}'),
        LogInfo(msg=f'VRPN server: {server}:{port}'),
        LogInfo(msg=f'Rigid body: {rigid_body}'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'rigid_body',
            default_value=os.environ.get('XINGYING_RIGID_BODY', 'yeshouxianbei'),
            description='Xingying/VRPN rigid body name.',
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
            'start_vrpn',
            default_value='true',
            description='Start vrpn_mocap client.',
        ),
        DeclareLaunchArgument(
            'record',
            default_value='true',
            description='Record raw and transformed topics to rosbag.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
