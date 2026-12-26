#!/usr/bin/env python3
"""Turn a recorded lap into a list of points and a picture.

Run in WSL:  python3 show_lap.py ~/rc_ws/first_lap
Makes:       first_lap.csv (x, y, yaw) and first_lap.png, beside the recording
"""
import csv
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

TOPIC = "/ackermann_controller/odometry"
SPACING = 0.05                 # keep one point every 5 cm
START_X, START_Y = 0.0, 3.0    # where the launch file places the car in Gazebo


def flat(x, y, q):
    """Position and heading on the floor, from a ROS position and quaternion."""
    return (x, y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z)))


def combine(a, b):
    """Apply pose b, which is measured from pose a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    yaw = a[2] + b[2]
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(yaw), math.cos(yaw)))


def read_poses(folder):
    """Return the path and its source: SLAM if it was recorded, else the wheels."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id=""),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    wheels, slam, correction = [], [], None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == TOPIC:
            pose = deserialize_message(data, Odometry).pose.pose
            wheels.append(flat(pose.position.x, pose.position.y, pose.orientation))
        elif topic == "/tf":
            for tf in deserialize_message(data, TFMessage).transforms:
                move = tf.transform.translation
                pose = flat(move.x, move.y, tf.transform.rotation)
                link = (tf.header.frame_id, tf.child_frame_id)
                if link == ("map", "odom"):
                    correction = pose
                elif link == ("odom", "base_footprint") and correction:
                    slam.append(combine(correction, pose))
    return (slam, "SLAM") if slam else (wheels, "wheels only")


def thin(poses):
    kept = [poses[0]]
    for pose in poses[1:]:
        if math.dist(pose[:2], kept[-1][:2]) >= SPACING:
            kept.append(pose)
    return kept


def draw(points, picture, source):
    xs = [p[0] + START_X for p in points]
    ys = [p[1] + START_Y for p in points]
    fig, ax = plt.subplots(figsize=(10, 7))
    ax.add_patch(plt.Rectangle((-5.95, -3.95), 11.9, 7.9, fill=False, lw=3, ec="dimgray"))
    ax.add_patch(plt.Rectangle((-3, -2), 6, 4, fc="lightgray", ec="dimgray"))
    ax.plot(xs, ys, color="tab:orange", lw=2, label="Your lap")
    ax.plot(xs[0], ys[0], "o", color="tab:green", ms=11, label="Start")
    ax.plot(xs[-1], ys[-1], "s", color="tab:red", ms=9, label="End")
    ax.text(0, 0, "Island", ha="center", va="center")
    ax.set(aspect="equal", xlabel="x (m)", ylabel="y (m)", title=f"Recorded lap (position from {source})")
    ax.margins(0.05)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1))
    fig.savefig(picture, dpi=130, bbox_inches="tight")


def main():
    if len(sys.argv) != 2:
        sys.exit("Use: python3 show_lap.py ~/rc_ws/first_lap")
    folder = Path(sys.argv[1]).expanduser().resolve()
    if not folder.is_dir():
        sys.exit(f"Can't find the recording: {folder}")
    poses, source = read_poses(folder)
    if not poses:
        sys.exit("No car positions in that recording")
    print(f"Position from: {source}")
    points = thin(poses)

    table = folder.parent / f"{folder.name}.csv"
    picture = folder.parent / f"{folder.name}.png"
    with open(table, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["x", "y", "yaw"])
        writer.writerows([f"{v:.4f}" for v in p] for p in points)
    draw(points, picture, source)

    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
    gap = math.dist(points[0][:2], points[-1][:2])
    print(f"Points kept: {len(points)}")
    print(f"Distance driven: {length:.1f} m")
    print(f"Gap between start and end: {gap:.2f} m")
    print(f"Saved {table}\nSaved {picture}")


if __name__ == "__main__":
    main()
