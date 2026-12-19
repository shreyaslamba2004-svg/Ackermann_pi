#!/usr/bin/env python3
"""Remove the gyro's bias, learned whenever the robot is standing still.

The problem (measured 2026-12-15)
    Parked, the gyro's z axis reads about -0.0026 rad/s although nothing
    turns. The IMU filter adds that up into a heading that creeps about 9
    degrees a minute; the EKF takes its heading from the IMU, and SLAM only
    corrects it after the robot has moved. The vendor's two bias fixes do not
    catch it: imu_calib's offsets are fixed, and the complementary filter only
    estimates bias when its strict "perfectly steady" test passes.

Where it sits
    /ros_robot_controller/imu_raw -> imu_calib -> imu_corrected
        -> gyro_bias -> imu_unbiased -> complementary filter -> /imu -> EKF
    (wired up in launch/my_bringup.launch.py; vendor files unchanged)

How it works
    Standing still means both:
      - drive_controller has commanded zero speed for at least settle_time
        (from /drive/status), so the wheels are not driving, and
      - the gyro itself reads less than still_rate on every axis, so the
        robot is not being carried or turned by hand.
    While standing still, the bias of each axis is learned with a slow
    running average:  bias += (reading - bias) * dt / time_constant
    (an exponential average over about time_constant seconds, so one bump
    barely moves it). Every message is passed on with the bias subtracted.
    Until the first still period has been learned, the bias is 0, which is
    exactly the vendor's behaviour.

    If /drive/status is missing (drive_controller not running), the node
    still learns, using the gyro test alone, which is less safe but still
    stops at the first real turn.

Inputs   imu_corrected (sensor_msgs/Imu), /drive/status (std_msgs/String JSON)
Outputs  imu_unbiased (sensor_msgs/Imu), gyro_bias/bias (geometry_msgs/Vector3)

Known limits
    - The bias is only updated when parked; if it changes while driving (for
      example as the board warms up), the change is caught at the next stop.
    - A very slow hand-turn below still_rate while "stopped" would be
      learned as bias. still_rate is set well above the bias itself.
"""
import json
import time

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class GyroBias(Node):
    """ROS node: see the module docstring."""

    def __init__(self):
        super().__init__('gyro_bias')
        p = self.declare_parameter
        self.time_constant = p('time_constant', 10.0).value   # s, averaging window
        self.settle_time = p('settle_time', 1.0).value        # s stopped before learning
        self.still_rate = p('still_rate', 0.02).value         # rad/s, about 1.1 deg/s
        self.status_timeout = p('status_timeout', 1.0).value  # s
        self.bias = [0.0, 0.0, 0.0]
        self.learned_time = 0.0        # seconds of still data learned so far
        self.stopped_since = None      # when drive_controller last went to zero speed
        self.status_time = 0.0
        self.last_stamp = None
        self.create_subscription(Imu, 'imu_corrected', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, '/drive/status', self.on_status, 10)
        # Reliable delivery (a plain queue depth): the vendor's complementary
        # filter subscribes reliably, and ROS will not connect a best-effort
        # publisher to a reliable subscriber (seen 2026-12-19: the filter
        # received nothing and /imu stopped).
        self.pub = self.create_publisher(Imu, 'imu_unbiased', 10)
        self.bias_pub = self.create_publisher(Vector3, 'gyro_bias/bias', 10)
        self.create_timer(5.0, self.report)

    def on_status(self, msg):
        """Track how long the drive command has been zero."""
        now = time.monotonic()
        self.status_time = now
        if abs(json.loads(msg.data).get('v', 0.0)) > 0.0:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now

    def standing_still(self, w):
        """True if the robot is commanded to stand and the gyro agrees."""
        now = time.monotonic()
        if now - self.status_time < self.status_timeout:
            if self.stopped_since is None or now - self.stopped_since < self.settle_time:
                return False
        return all(abs(c) < self.still_rate for c in w)

    def on_imu(self, msg):
        """Learn the bias if still, then pass the message on with it removed."""
        w = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        now = time.monotonic()
        dt = 0.0 if self.last_stamp is None else min(now - self.last_stamp, 0.1)
        self.last_stamp = now
        if dt > 0.0 and self.standing_still([c - b for c, b in zip(w, self.bias)]):
            # For the first time_constant seconds use a plain average (k = dt /
            # time learned) so the first estimate arrives fast, then the slow
            # running average.
            self.learned_time += dt
            k = dt / min(self.learned_time, self.time_constant)
            self.bias = [b + (c - b) * k for c, b in zip(w, self.bias)]
        msg.angular_velocity.x = w[0] - self.bias[0]
        msg.angular_velocity.y = w[1] - self.bias[1]
        msg.angular_velocity.z = w[2] - self.bias[2]
        self.pub.publish(msg)

    def report(self):
        """Publish (and log now and then) the current bias."""
        self.bias_pub.publish(Vector3(x=self.bias[0], y=self.bias[1], z=self.bias[2]))
        self.get_logger().info(
            f'gyro bias z {self.bias[2]:+.5f} rad/s ({self.learned_time:.0f} s of still data)',
            throttle_duration_sec=60.0)


def main():
    rclpy.init()
    node = GyroBias()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
