#!/usr/bin/env python3
"""Measure how far and how much the robot turned, by three sources at once.

What it does
    Records the robot's pose when it starts, then prints, live, how far the
    robot has moved and how much it has turned since then, as seen by:
      - /odom_raw : the vendor's dead reckoning from the COMMANDED speed and
                    turn rate (no wheel encoders reach the Pi),
      - /odom     : the vendor's EKF (robot_localization), which fuses
                    /odom_raw's speed with the IMU's heading,
      - /imu      : the IMU's own yaw (heading) only.
    Press Enter to print a final line and reset the start point; Ctrl+C quits.

Why
    Piece 2 calibrates odometry against a tape measure: drive a taped distance
    or a measured turn, then compare these numbers with the tape. Piece 3 uses
    it to see the heading error of a straight run with and without the PID.

Inputs   /odom_raw, /odom (nav_msgs/Odometry), /imu (sensor_msgs/Imu)
Outputs  text on the terminal only. It never moves the robot.

Run (inside the container, package built and sourced):
    ros2 run ackermann_pi odom_check.py
"""
import math
import select
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def yaw_from_quaternion(q):
    """Return the yaw (rotation about z, radians) of a quaternion.

    A quaternion (x, y, z, w) stores a 3D rotation. For a robot on a flat
    floor only the rotation about the vertical axis matters, and it is
        yaw = atan2(2 (w z + x y), 1 - 2 (y^2 + z^2)).
    """
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    """Wrap an angle into -pi..pi so that 359 degrees reads as -1 degree."""
    return math.atan2(math.sin(angle), math.cos(angle))


class Track:
    """Follows one pose source: its start pose and its total heading change.

    Heading is UNWRAPPED (summed in small steps) so a full turn reads 360
    degrees, not 0.
    """

    def __init__(self):
        self.start = None       # (x, y) at the start, metres
        self.last_yaw = None    # yaw of the previous message, radians
        self.turned = 0.0       # total heading change since the start, radians
        self.xy = None          # latest (x, y)
        self.path = 0.0         # distance along the path, metres

    def reset(self):
        """Make the current pose the new start point."""
        self.start = self.xy
        self.turned = 0.0
        self.path = 0.0

    def update(self, x, y, yaw):
        """Add one new pose reading (x, y may be None for the IMU)."""
        if self.last_yaw is not None:
            self.turned += wrap(yaw - self.last_yaw)
        self.last_yaw = yaw
        if x is not None:
            if self.xy is not None:
                self.path += math.hypot(x - self.xy[0], y - self.xy[1])
            self.xy = (x, y)
            if self.start is None:
                self.start = self.xy

    def text(self):
        """One short summary: straight-line distance, path length, turn."""
        turned = f'{math.degrees(self.turned):7.1f} deg'
        if self.xy is None or self.start is None:
            return f'{"":>23}{turned}'
        dist = math.hypot(self.xy[0] - self.start[0], self.xy[1] - self.start[1])
        return f'{dist:6.3f} m ({self.path:6.3f} path) {turned}'


def main():
    rclpy.init()
    node = rclpy.create_node('odom_check')
    tracks = {'odom_raw': Track(), 'odom': Track(), 'imu': Track()}

    def on_odom(name):
        def callback(msg):
            p = msg.pose.pose
            tracks[name].update(p.position.x, p.position.y,
                                yaw_from_quaternion(p.orientation))
        return callback

    node.create_subscription(Odometry, '/odom_raw', on_odom('odom_raw'), 10)
    node.create_subscription(Odometry, '/odom', on_odom('odom'), 10)
    node.create_subscription(
        Imu, '/imu',
        lambda m: tracks['imu'].update(None, None, yaw_from_quaternion(m.orientation)),
        qos_profile_sensor_data)

    print('Distance from start (path length) and heading change. Enter = mark and reset, Ctrl+C = quit')
    count = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            count += 1
            line = '  '.join(f'{k}: {t.text()}' for k, t in tracks.items())
            if count % 4 == 0:                   # about 5 times a second
                print('\r' + line, end='', flush=True)
            if select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                print('\nMARK ' + line)
                for t in tracks.values():
                    t.reset()
    except KeyboardInterrupt:
        pass
    finally:
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
