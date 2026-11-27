#!/usr/bin/env python3
"""Measure a Gazebo sensor's real output rate directly on gz-transport (no ROS, no bridge).

Reports messages per wall-clock second AND per simulated second, plus the largest gap in
sim time. If the sim-time rate matches the configured rate, rendering keeps up and any
slowdown seen in ROS comes from the bridge or the measuring tool.

Usage:  python3 gz_hz.py [/scan/points|/scan] [seconds]
Needs:  sudo apt install python3-gz-transport13 python3-gz-msgs10
"""
import sys
import time

from gz.transport13 import Node
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

topic = sys.argv[1] if len(sys.argv) > 1 else "/scan/points"
duration = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
msg_type = PointCloudPacked if topic.endswith("points") else LaserScan

sim_t, wall_t = [], []


def callback(msg):
    sim_t.append(msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9)
    wall_t.append(time.time())


node = Node()
if not node.subscribe(msg_type, topic, callback):
    sys.exit(f"could not subscribe to {topic}")
print(f"listening on {topic} for {duration:.0f} s ...")
time.sleep(duration)

n = len(sim_t)
if n < 2:
    sys.exit(f"received {n} messages: is Gazebo running and publishing {topic}?")
gaps = [b - a for a, b in zip(sim_t, sim_t[1:])]
print(f"messages:             {n}")
print(f"rate (wall clock):    {(n - 1) / (wall_t[-1] - wall_t[0]):.2f} Hz")
print(f"rate (sim time):      {(n - 1) / (sim_t[-1] - sim_t[0]):.2f} Hz")
print(f"max gap (sim time):   {max(gaps):.3f} s")
print(f"real-time factor:     {(sim_t[-1] - sim_t[0]) / (wall_t[-1] - wall_t[0]):.2f}")
