#!/usr/bin/env python3
"""Republish the lidar scan with the same number of readings every time.

The lidar driver sends between 446 and 450 readings per turn, depending on how
fast the motor happened to spin. slam_toolbox fixes the number it expects from
the first scan and throws away every scan with a different count (about four
in five). This node sorts each scan's readings into 450 fixed slots of 0.8
degrees and publishes the result on /scan.
"""
import math

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SLOTS = 450                         # readings per turn in the output
STEP = 2.0 * math.pi / SLOTS        # angle between slots, radians (0.8 degrees)


def main():
    rclpy.init()
    node = rclpy.create_node('scan_fix')
    pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)

    def on_scan(scan):
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        slot = np.rint(angles / STEP).astype(int) % SLOTS
        good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)

        out = np.full(SLOTS, np.inf, dtype=np.float32)
        # where two readings land in one slot, keep the nearer
        np.minimum.at(out, slot[good], ranges[good])

        fixed = LaserScan()
        fixed.header = scan.header          # same time stamp and frame as the original
        fixed.angle_min = 0.0
        fixed.angle_max = STEP * (SLOTS - 1)
        fixed.angle_increment = STEP
        fixed.time_increment = scan.scan_time / SLOTS
        fixed.scan_time = scan.scan_time
        fixed.range_min = scan.range_min
        fixed.range_max = scan.range_max
        fixed.ranges = out.tolist()
        pub.publish(fixed)

    node.create_subscription(LaserScan, '/scan_raw', on_scan, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
