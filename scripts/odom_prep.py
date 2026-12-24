#!/usr/bin/env python3
"""Gives the EKF's two speed sources honest uncertainties (piece 7).

The robot has no wheel encoders. Its two ways of knowing its speed are:
    /odom_raw   the vendor's odometry: the COMMANDED speed and turn rate. It
                claims to be almost certain (variance 1e-9), but if a wheel
                slips, the robot is held or lifted, or it is pushed, the
                command and the real motion differ.
    /odom_rf2o  rf2o_laser_odometry: the speed worked out by matching each
                lidar scan with the one before. It says 0 for every variance
                (measured 2026-12-19), which robot_localization would read as
                "perfect".
Fed in as they come, the EKF would trust the command completely and the lidar
would change nothing. This node republishes both, unchanged except for the
twist covariance (and pose covariance, unused), so the EKF can weigh them:
    /odom_raw  -> /odom_cmd    vx sd 20 cm/s, vy sd 1 cm/s, turn rate sd 0.1 rad/s
    /odom_rf2o -> /odom_lidar  vx sd 1 cm/s, vy sd 1 cm/s
The command's vx sd is wide because it arrives at 50 Hz and the lidar at
10 Hz, and the EKF weighs every message: with sd 5 cm/s, wheels spinning in
the air (2026-12-19) gave lidar 0.5 cm, command 75 cm and EKF 27.5 cm.
rf2o sees the robot moving backwards: driving forward (2026-12-19) its vx was
about -0.09 m/s and its pose went to negative x. The cause: /scan runs from
0 to 2*pi (0 = straight ahead) but rf2o takes beam angles as centred on
straight ahead (-pi to +pi), so to rf2o the lidar faces backwards. Its
distance is right (1.933, 1.921 and 1.902 m against 1.96, 1.96 and 1.94 m by
tape) and turning is unaffected; forward and sideways come out negated. So
/odom_lidar's twist is worked out here from rf2o's poses (the change between
consecutive messages over the time between their stamps, in the robot's own
directions) and, with lidar_backwards true, its vx and vy are negated. The
lidar's 1 cm offset from the robot's centre makes the negation very slightly
off while turning; that is ignored. /scan itself is left alone because
drive_controller, depth_scan and the GUI rely on its layout.
Measured parked 2026-12-19: rf2o's vx noise sd 7 mm/s; its turn rate jumped
by up to 0.03 rad/s, so the EKF takes turn rate from the IMU and only speed
from the lidar (see my_bringup.launch.py).

Parked: matching noisy scans never gives exactly zero, so the position crept
about 26 cm in 5 min with the robot standing still (2026-12-23). While the
commanded speed has been zero for still_hold seconds AND the lidar speed
averaged over still_window scans is below still_speed, /odom_lidar says exactly
zero. Parked for 40 s, that average reached at most 1.2 cm/s, and the slowest
driving is 6 cm/s, so 3 cm/s separates them. Pushed faster than that, the robot
still sees the motion; a slower push is missed (localisation corrects it).
still_speed 0 turns this off.

Parameters (standard deviations, m/s and rad/s): cmd_vx_sd, cmd_vy_sd,
cmd_wz_sd, lidar_vx_sd, lidar_vy_sd; lidar_backwards (bool, default true);
still_speed (m/s), still_hold (s), still_window (scans).
"""
import math
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

UNUSED = 1e6          # variance for values the EKF is not told to use


class Parked:
    """Decides whether the robot is standing still (see Parked above)."""

    def __init__(self, speed, hold, window):
        self.speed, self.hold = speed, hold
        self.recent = deque(maxlen=window)      # last lidar speeds (vx, vy)
        self.zero_since = None                  # when the command became zero; None = moving

    def command(self, now, moving):
        if moving:
            self.zero_since = None
        elif self.zero_since is None:
            self.zero_since = now

    def still(self, now, vx, vy):
        self.recent.append((vx, vy))
        if self.zero_since is None or now - self.zero_since < self.hold:
            return False
        if len(self.recent) < self.recent.maxlen:
            return False
        n = len(self.recent)
        return math.hypot(sum(v[0] for v in self.recent) / n,
                          sum(v[1] for v in self.recent) / n) < self.speed


class OdomPrep(Node):
    def __init__(self):
        super().__init__('odom_prep')
        sd = {name: self.declare_parameter(name, value).value for name, value in (
            ('cmd_vx_sd', 0.2), ('cmd_vy_sd', 0.01), ('cmd_wz_sd', 0.1),
            ('lidar_vx_sd', 0.01), ('lidar_vy_sd', 0.01))}
        self.flip = -1.0 if self.declare_parameter('lidar_backwards', True).value else 1.0
        self.parked = Parked(self.declare_parameter('still_speed', 0.03).value,
                             self.declare_parameter('still_hold', 0.5).value,
                             self.declare_parameter('still_window', 10).value)
        # diagonal of a 6x6 covariance: x, y, z, roll, pitch, yaw
        self.cmd_var = [sd['cmd_vx_sd'] ** 2, sd['cmd_vy_sd'] ** 2, UNUSED, UNUSED, UNUSED,
                        sd['cmd_wz_sd'] ** 2]
        self.lidar_var = [sd['lidar_vx_sd'] ** 2, sd['lidar_vy_sd'] ** 2, UNUSED, UNUSED, UNUSED,
                          UNUSED]
        self.cmd_pub = self.create_publisher(Odometry, 'odom_cmd', 10)
        self.lidar_pub = self.create_publisher(Odometry, 'odom_lidar', 10)
        self.create_subscription(Odometry, 'odom_raw', self.command, 10)
        self.create_subscription(Odometry, 'odom_rf2o', self.lidar, 10)
        self.last = None                  # (time, x, y, yaw) of the last rf2o pose

    def command(self, msg):
        """Note whether the robot is being driven, then relay."""
        t = msg.twist.twist
        self.parked.command(time.monotonic(),
                            abs(t.linear.x) + abs(t.linear.y) + abs(t.angular.z) > 1e-6)
        self.relay(msg, self.cmd_var, self.cmd_pub)

    def lidar(self, msg):
        """Replace rf2o's twist with one worked out from its poses, then relay."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        last, self.last = self.last, (t, p.x, p.y, yaw)
        if last is None or not 0.0 < t - last[0] < 1.0:
            return                        # first message, or a gap: no speed yet
        dt = t - last[0]
        dx, dy = p.x - last[1], p.y - last[2]
        mid = last[3] + math.atan2(math.sin(yaw - last[3]), math.cos(yaw - last[3])) / 2.0
        tw = msg.twist.twist
        tw.linear.x = self.flip * (dx * math.cos(mid) + dy * math.sin(mid)) / dt    # forward
        tw.linear.y = self.flip * (-dx * math.sin(mid) + dy * math.cos(mid)) / dt   # to the left
        tw.angular.z = math.atan2(math.sin(yaw - last[3]), math.cos(yaw - last[3])) / dt
        if self.parked.still(time.monotonic(), tw.linear.x, tw.linear.y):
            tw.linear.x = tw.linear.y = 0.0
        self.relay(msg, self.lidar_var, self.lidar_pub)

    @staticmethod
    def relay(msg, variances, pub):
        cov = [0.0] * 36
        for i, v in enumerate(variances):
            cov[i * 7] = v
        msg.twist.covariance = cov
        msg.pose.covariance = [UNUSED if i % 7 == 0 else 0.0 for i in range(36)]
        pub.publish(msg)


def main():
    rclpy.init()
    node = OdomPrep()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
