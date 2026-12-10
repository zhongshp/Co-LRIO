#!/usr/bin/env python3
"""Minimal S3E bag player for ROS 2 Foxy.

Foxy's `ros2 bag play` has no --clock (added in Galactic), but Co-LRIO runs with
use_sim_time:=true and subscribes to /robot_<i>/{velodyne_points,imu/data,
nlink_linktrack_nodeframe2}, while the S3E bags publish /Alpha|/Bob|/Carol/...
rosbag2_py is not packaged for Foxy, so this player reads the .db3 (sqlite3) directly, publishes only the topics Co-LRIO
needs under the robot_<i> namespaces (Alpha->robot_0, Bob->robot_1,
Carol->robot_2, matching the extrinsics in config/co_lrio_params.yaml), and
publishes /clock from the bag time.

usage: s3e_player.py <bag_dir> [--rate R] [--duration S]
"""
import argparse
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosgraph_msgs.msg import Clock
import glob
import os
import sqlite3

ROBOTS = {'Alpha': 'robot_0', 'Bob': 'robot_1', 'Carol': 'robot_2'}
KEEP = ('velodyne_points', 'imu/data', 'nlink_linktrack_nodeframe2')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--duration', type=float, default=0.0,
                    help='stop after this many bag seconds (0 = whole bag)')
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('s3e_player')
    db = a.bag if a.bag.endswith('.db3') else sorted(glob.glob(os.path.join(a.bag, '*.db3')))[0]
    con = sqlite3.connect(db)
    tid = {}
    types = {}
    for i, name, typ in con.execute('SELECT id, name, type FROM topics'):
        types[name] = typ
        tid[i] = name

    qos = QoSProfile(depth=2000, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    pubs, classes = {}, {}
    for name, typ in types.items():
        parts = name.strip('/').split('/', 1)
        if len(parts) == 2 and parts[0] in ROBOTS and parts[1] in KEEP:
            out = '/%s/%s' % (ROBOTS[parts[0]], parts[1])
            classes[name] = get_message(typ)
            pubs[name] = node.create_publisher(classes[name], out, qos)
            print('[player] %s -> %s (%s)' % (name, out, typ), flush=True)
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    time.sleep(2.0)  # let discovery settle

    ids = [i for i, n in tid.items() if n in pubs]
    index = con.execute('SELECT id, topic_id, timestamp FROM messages WHERE topic_id IN (%s) '
                        'ORDER BY timestamp' % ','.join(map(str, ids))).fetchall()
    print('[player] %d messages to play' % len(index), flush=True)

    t0_bag = None
    t0_wall = None
    counts = {k: 0 for k in pubs}
    last_clock = 0
    last_report = 0.0
    for mid, topic_id, t in index:
        if not rclpy.ok():
            break
        topic = tid[topic_id]
        if t0_bag is None:
            t0_bag, t0_wall = t, time.monotonic()
        rel = (t - t0_bag) * 1e-9
        if a.duration and rel > a.duration:
            break
        delay = t0_wall + rel / a.rate - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        if t - last_clock > 2_000_000:  # /clock at <= 500 Hz
            c = Clock()
            c.clock.sec, c.clock.nanosec = divmod(t, 1_000_000_000)
            clock_pub.publish(c)
            last_clock = t
        data = con.execute('SELECT data FROM messages WHERE id=?', (mid,)).fetchone()[0]
        pubs[topic].publish(deserialize_message(data, classes[topic]))
        counts[topic] += 1
        if rel - last_report >= 10.0:
            print('[player] bag t=%.1f s' % rel, flush=True)
            last_report = rel
    # keep the clock alive a little so the back end can finish
    for _ in range(50):
        c = Clock()
        c.clock.sec, c.clock.nanosec = divmod(last_clock, 1_000_000_000)
        clock_pub.publish(c)
        time.sleep(0.1)
    for k, v in counts.items():
        print('[player] published %6d msgs from %s' % (v, k), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
