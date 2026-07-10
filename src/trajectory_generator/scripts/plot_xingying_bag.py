#!/usr/bin/env python3
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_pose_topic(bag_dir: Path, topic: str):
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)

    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if topic not in topic_types:
        available = "\n  ".join(sorted(topic_types))
        raise RuntimeError(f"Topic {topic} not found. Available topics:\n  {available}")

    msg_type = get_message(topic_types[topic])
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))

    times = []
    points = []
    while reader.has_next():
        topic_name, data, stamp_ns = reader.read_next()
        if topic_name != topic:
            continue
        msg = deserialize_message(data, msg_type)
        times.append(stamp_ns * 1e-9)
        points.append([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ])

    if not points:
        raise RuntimeError(f"Topic {topic} exists but has no pose messages")

    times = np.asarray(times)
    times = times - times[0]
    return times, np.asarray(points)


def set_axes_equal(ax, points):
    mins = points.min(axis=0)
    maxs = points.max(axis=0)
    center = (mins + maxs) / 2.0
    radius = float(np.max(maxs - mins) / 2.0)
    if radius < 1e-6:
        radius = 0.5

    ax.set_xlim(center[0] - radius, center[0] + radius)
    ax.set_ylim(center[1] - radius, center[1] + radius)
    ax.set_zlim(center[2] - radius, center[2] + radius)


def plot_track(ax, points, title, labels):
    ax.plot(points[:, 0], points[:, 1], points[:, 2], linewidth=1.4)
    ax.scatter(points[0, 0], points[0, 1], points[0, 2], s=40, c="green", label="start")
    ax.scatter(points[-1, 0], points[-1, 1], points[-1, 2], s=40, c="red", label="end")
    ax.set_title(title)
    ax.set_xlabel(labels[0])
    ax.set_ylabel(labels[1])
    ax.set_zlabel(labels[2])
    ax.legend(loc="best")
    ax.grid(True)
    set_axes_equal(ax, points)


def summarize(name, times, points):
    span = points.max(axis=0) - points.min(axis=0)
    dist = np.linalg.norm(np.diff(points, axis=0), axis=1).sum() if len(points) > 1 else 0.0
    print(f"{name}:")
    print(f"  samples: {len(points)}")
    print(f"  duration: {times[-1]:.3f} s")
    print(f"  start: [{points[0,0]:.3f}, {points[0,1]:.3f}, {points[0,2]:.3f}]")
    print(f"  end:   [{points[-1,0]:.3f}, {points[-1,1]:.3f}, {points[-1,2]:.3f}]")
    print(f"  span:  [{span[0]:.3f}, {span[1]:.3f}, {span[2]:.3f}] m")
    print(f"  path length: {dist:.3f} m")


def main():
    parser = argparse.ArgumentParser(description="Plot Xingying transformed 3D pose from a rosbag2 MCAP bag.")
    parser.add_argument(
        "bag",
        nargs="?",
        default="/home/d1c/ros2_ws/logs/xingying_test_20260611_131121",
        help="Path to rosbag2 directory",
    )
    parser.add_argument("--ned-topic", default="/xingying/pose_ned")
    parser.add_argument("--enu-topic", default="/real_trajectory")
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    bag_dir = Path(args.bag).expanduser().resolve()
    if not bag_dir.exists():
        raise FileNotFoundError(bag_dir)

    ned_t, ned_points = read_pose_topic(bag_dir, args.ned_topic)
    enu_t, enu_points = read_pose_topic(bag_dir, args.enu_topic)

    summarize(args.ned_topic, ned_t, ned_points)
    summarize(args.enu_topic, enu_t, enu_points)

    output = Path(args.output).expanduser().resolve() if args.output else bag_dir / "xingying_3d_trajectory.png"

    fig = plt.figure(figsize=(14, 6.5), constrained_layout=True)
    ax_ned = fig.add_subplot(1, 2, 1, projection="3d")
    ax_enu = fig.add_subplot(1, 2, 2, projection="3d")

    plot_track(ax_ned, ned_points, "Xingying -> PX4 NED", ("N / x (m)", "E / y (m)", "D / z (m)"))
    plot_track(ax_enu, enu_points, "Xingying -> ENU map", ("E / x (m)", "N / y (m)", "U / z (m)"))

    fig.suptitle(f"Xingying transformed trajectory\n{bag_dir.name}", fontsize=14)
    fig.savefig(output, dpi=180)
    print(f"saved: {output}")


if __name__ == "__main__":
    main()
