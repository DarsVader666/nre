#!/usr/bin/python3

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message


ACTUAL_TOPIC = '/mavros/local_position/odom'
REFERENCE_TOPIC = '/nmpc/reference'


def latest_bag():
    log_dir = Path.home() / 'ros2_ws' / 'logs'
    bags = [path for path in log_dir.glob('nmpc_gazebo*') if path.is_dir()]
    return max(bags, key=lambda path: path.stat().st_mtime) if bags else None


def storage_id(bag):
    if any(bag.glob('*.mcap')):
        return 'mcap'
    if any(bag.glob('*.db3')):
        return 'sqlite3'
    raise RuntimeError(f'No .mcap or .db3 file found in {bag}')


def read_trajectories(bag):
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id=storage_id(bag)),
        ConverterOptions('', ''),
    )

    topic_types = {
        item.name: item.type for item in reader.get_all_topics_and_types()
    }
    missing = [
        topic for topic in (ACTUAL_TOPIC, REFERENCE_TOPIC)
        if topic not in topic_types
    ]
    if missing:
        raise RuntimeError(f'Missing topics in bag: {", ".join(missing)}')

    message_types = {
        topic: get_message(topic_types[topic])
        for topic in (ACTUAL_TOPIC, REFERENCE_TOPIC)
    }
    actual = []
    reference = []

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in message_types:
            continue

        msg = deserialize_message(data, message_types[topic])
        position = msg.pose.pose.position
        point = (position.x, position.y, position.z)
        if topic == ACTUAL_TOPIC:
            actual.append(point)
        else:
            reference.append(point)

    if not actual or not reference:
        raise RuntimeError('Actual or reference trajectory is empty')
    return np.asarray(actual), np.asarray(reference)


def set_equal_axes(ax, actual, reference):
    points = np.vstack((actual, reference))
    minimum = points.min(axis=0)
    maximum = points.max(axis=0)
    center = (minimum + maximum) / 2.0
    radius = max((maximum - minimum).max() / 2.0, 0.1)

    ax.set_xlim(center[0] - radius, center[0] + radius)
    ax.set_ylim(center[1] - radius, center[1] + radius)
    ax.set_zlim(center[2] - radius, center[2] + radius)
    ax.set_box_aspect((1, 1, 1))


def main():
    default_bag = latest_bag()
    parser = argparse.ArgumentParser(
        description='Plot NMPC reference and actual trajectories in one 3D figure.'
    )
    parser.add_argument(
        'bag', nargs='?', type=Path, default=default_bag,
        help='rosbag directory; defaults to the latest nmpc_gazebo bag',
    )
    parser.add_argument('--output', '-o', type=Path, help='save figure as PNG/PDF')
    parser.add_argument('--stride', type=int, default=1, help='plot every Nth point')
    parser.add_argument('--no-show', action='store_true', help='do not open a window')
    args = parser.parse_args()

    if args.bag is None:
        parser.error('No bag supplied and no nmpc_gazebo bag found in ~/ros2_ws/logs')
    if not args.bag.is_dir():
        parser.error(f'Bag directory does not exist: {args.bag}')
    if args.stride < 1:
        parser.error('--stride must be at least 1')

    actual, reference = read_trajectories(args.bag)
    actual = actual[::args.stride]
    reference = reference[::args.stride]

    figure = plt.figure(figsize=(10, 8))
    axis = figure.add_subplot(111, projection='3d')
    axis.plot(
        reference[:, 0], reference[:, 1], reference[:, 2],
        color='tab:orange', linewidth=2.5, label='Reference trajectory',
    )
    axis.plot(
        actual[:, 0], actual[:, 1], actual[:, 2],
        color='tab:blue', linewidth=1.8, label='Actual trajectory',
    )
    axis.scatter(*reference[0], color='green', s=45, label='Start')
    axis.scatter(*reference[-1], color='red', s=45, label='Target')
    axis.set_xlabel('X / m')
    axis.set_ylabel('Y / m')
    axis.set_zlabel('Z / m')
    axis.set_title(f'NMPC 3D trajectory tracking\n{args.bag.name}')
    axis.legend()
    axis.grid(True)
    set_equal_axes(axis, actual, reference)
    figure.tight_layout()

    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(args.output, dpi=180, bbox_inches='tight')
        print(f'Saved figure: {args.output}')
    if not args.no_show:
        plt.show()


if __name__ == '__main__':
    main()
