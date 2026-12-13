#!/usr/bin/env python3
"""Recorded ToF frames (<log>_frames.csv) -> a ROS 2 bag (mcap) for MOLA LiDAR odometry.
Runs inside the ros2_localization container (rclpy, rosbag2_py). Used by run_mola_offline.sh.

  python3 frames_to_bag.py <frames.csv> <output bag directory> [--accumulate N]

Each frame becomes one sensor_msgs/PointCloud2 on /lidar, frame base_link, stamped with the
frame's time: the frame's horizontal ToF points (x forward, y left, z = 0), i.e. what our
SLAM was fed. --accumulate N: each cloud also carries the previous N-1 frames' points,
moved into the current frame with the frame log's odometry (an experiment for sparse scans;
default 1 = raw frames).
"""
import argparse
import csv
import math
import struct

import rosbag2_py
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2, PointField


def read_frames(path):
    out = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            pts = [tuple(map(float, p.split(':'))) for p in r['points'].split(';') if p]
            out.append((float(r['t']), (float(r['odom_x']), float(r['odom_y']), float(r['odom_yaw'])), pts))
    return out


def to_frame(pose_now, pose_then, pts):
    """Points seen from pose_then, expressed in the body frame at pose_now (SE2)."""
    (x0, y0, a0), (x1, y1, a1) = pose_now, pose_then
    out = []
    for px, py in pts:
        wx = x1 + math.cos(a1) * px - math.sin(a1) * py
        wy = y1 + math.sin(a1) * px + math.cos(a1) * py
        dx, dy = wx - x0, wy - y0
        out.append((math.cos(a0) * dx + math.sin(a0) * dy, -math.sin(a0) * dx + math.cos(a0) * dy))
    return out


def cloud(t, pts):
    m = PointCloud2()
    m.header.stamp.sec = int(t)
    m.header.stamp.nanosec = int(round((t - int(t)) * 1e9)) % 1000000000
    m.header.frame_id = 'base_link'
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
    m.is_bigendian = False
    m.point_step, m.row_step = 12, 12 * len(pts)
    m.is_dense = True
    m.data = b''.join(struct.pack('<3f', x, y, 0.0) for x, y in pts)
    return m


def topic(name, typ):
    try:                                   # Jazzy: TopicMetadata(id, name, type, format)
        return rosbag2_py.TopicMetadata(id=0, name=name, type=typ, serialization_format='cdr')
    except TypeError:
        return rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('frames')
    ap.add_argument('out')
    ap.add_argument('--accumulate', type=int, default=1)
    args = ap.parse_args()
    frames = read_frames(args.frames)
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=args.out, storage_id='mcap'),
           rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    w.create_topic(topic('/lidar', 'sensor_msgs/msg/PointCloud2'))
    n_pts = 0
    for i, (t, pose, pts) in enumerate(frames):
        allp = list(pts)
        for j in range(max(0, i - args.accumulate + 1), i):
            allp += to_frame(pose, frames[j][1], frames[j][2])
        n_pts += len(allp)
        w.write('/lidar', serialize_message(cloud(t, allp)), int(round(t * 1e9)))
    del w
    print(f'{len(frames)} clouds, {n_pts / max(1, len(frames)):.1f} points each on average -> {args.out}')


if __name__ == '__main__':
    main()
