#!/usr/bin/env python3
"""Check a LaserScan: its rate, and the distance and noise in one direction.

What it does
    Listens to a scan topic (default /scan) for `seconds` seconds, then prints
    - the message rate (scans per second) and the longest gap,
    - the number of valid readings per scan,
    - for the chosen direction (default 0 deg = straight ahead, +-2 deg):
      mean distance, standard deviation (noise) and min/max.
    Used in piece 4 (lidar) to compare with a tape-measured wall distance, and
    in piece 5 with /depth_scan for a box at a known distance.

Inputs   any sensor_msgs/LaserScan topic
Outputs  text only; never moves the robot

Run (inside the container):
    ros2 run ackermann_pi scan_check.py                       # /scan, ahead, 10 s
    ros2 run ackermann_pi scan_check.py /scan 90 10           # to the left
    ros2 run ackermann_pi scan_check.py /depth_scan 0 10      # depth camera
"""
import math
import statistics
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

HALF_WIDTH_DEG = 2.0     # readings within this of the chosen direction count


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/scan'
    direction = math.radians(float(sys.argv[2])) if len(sys.argv) > 2 else 0.0
    seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0

    rclpy.init()
    node = rclpy.create_node('scan_check')
    stamps, valid_counts, distances = [], [], []

    def on_scan(scan):
        stamps.append(time.monotonic())
        valid = 0
        near = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
                continue
            valid += 1
            angle = scan.angle_min + i * scan.angle_increment
            off = math.atan2(math.sin(angle - direction), math.cos(angle - direction))
            if abs(off) <= math.radians(HALF_WIDTH_DEG):
                near.append(r)
        valid_counts.append(valid)
        if near:
            distances.append(min(near))      # nearest echo in the narrow cone

    node.create_subscription(LaserScan, topic, on_scan, qos_profile_sensor_data)
    print(f'Listening to {topic} for {seconds:.0f} s, direction {math.degrees(direction):.0f} deg ...')
    end = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    if len(stamps) < 2:
        print('No (or only one) scan received: is the topic right and the sensor running?')
    else:
        gaps = [b - a for a, b in zip(stamps, stamps[1:])]
        print(f'scans: {len(stamps)}, rate {(len(stamps) - 1) / (stamps[-1] - stamps[0]):.2f} Hz, '
              f'longest gap {max(gaps) * 1000:.0f} ms')
        print(f'valid readings per scan: mean {statistics.mean(valid_counts):.0f}, '
              f'min {min(valid_counts)}, max {max(valid_counts)}')
        if len(distances) >= 2:
            print(f'distance at {math.degrees(direction):.0f} deg: mean {statistics.mean(distances):.3f} m, '
                  f'std {statistics.stdev(distances) * 1000:.1f} mm, '
                  f'min {min(distances):.3f}, max {max(distances):.3f} ({len(distances)} scans)')
        else:
            print('No valid reading in that direction.')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
