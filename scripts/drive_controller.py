#!/usr/bin/env python3
"""The one gate every drive command passes through: e-stop, watchdog, PID.

Where it sits
    keyboard / GUI  --/cmd_vel_manual-->+
                                        +--> drive_controller --/controller/cmd_vel--> vendor odom_publisher --> motors, servo
    Nav2 (later)    --/cmd_vel_nav----->+
    Nothing else should publish on /controller/cmd_vel or /cmd_vel while this
    node runs, or it would bypass the stop logic.

What it does, every 1/rate seconds
    1. Pick the input: a fresh manual command wins over a fresh Nav2 command,
       so a person can always take over.
    2. Safety, in this order. Any one of them sends zero speed:
       - e-stop latched (/estop True; released only by /estop False),
       - watchdog: the chosen input is older than watchdog_timeout, or there
         is none (a crashed or disconnected sender cannot leave it driving),
       - collision guard: the lidar sees something closer than stop_distance
         in the direction of travel (front cone forward, rear cone reversing),
         or no scan has arrived for scan_timeout,
       - low-obstacle guard: something the depth camera saw (a shoe, a low box;
         the lidar looks over it) lies in the strip the robot is about to
         drive over. The camera is blind closer than about 0.3 m, so this
         uses depth_scan's memory of what it saw, /low_obstacles.
    3. Limit speed and turn rate to max_speed and max_yaw_rate.
    4. Heading correction, chosen by the `mode` parameter:
       - 'off'      : pass the turn rate through.
       - 'heading'  : PID heading hold. While driving straight (commanded turn
                      rate 0), hold the IMU yaw it had when straight driving
                      began. error = target yaw - yaw; output = turn rate.
       - 'yaw_rate' : PID on turn rate. target = commanded turn rate,
                      measurement = gyro z (low-pass filtered). Works in turns
                      too, needs no target yaw, but drifts slowly in heading.
       Both pause below min_pid_speed (a car-like robot cannot turn without
       moving, so the integral would only wind up) and when the IMU is stale.
    5. Steering trim: the robot pulls to one side with the servo centred. The
       trim adds a fixed steering angle (steer_trim_deg) to whatever is asked.
    6. Publish /controller/cmd_vel (geometry_msgs/Twist) and a status line on
       /drive/status (std_msgs/String, JSON) for the GUI.
    7. Steering servo (steer_servo_id > 0): the vendor driver always steers
       PWM servo 3, but on this robot the servo sits on header S3, which the
       board calls servo 1 (found 2026-12-20; until then the front wheels never
       turned and every turn came from the rear wheels' speed difference). So
       this node sends the servo the same angle the vendor would compute,
       delta = atan(L w / v) clipped to +-40 deg, on servo steer_servo_id.
       While stopped the servo is left where it is, as the vendor does.
       The wheels turn less than the pulse asks (linkage and tyre slip), so
       the angle is divided by steer_gain (measured actual / asked) before it
       becomes a pulse; the robot then turns at the rate it was asked for.
       At start-up the wheels are centred once, approached from the left
       (centre + 200, then centre): the steering has about 2.5 deg of
       backlash, and coming from one side every time makes "straight" the
       same on every boot.

Units and signs
    linear.x is speed in m/s (negative = reverse). angular.z is the YAW RATE
    in rad/s, positive = anticlockwise (left). The vendor converts it to a
    steering angle with the bicycle model, delta = atan(L * w / v), which
    already flips the wheels when reversing so the yaw rate keeps its sign.
    So the PID outputs need no sign change when reversing.

Inputs   /cmd_vel_manual, /cmd_vel_nav (Twist), /estop (std_msgs/Bool),
         /imu (sensor_msgs/Imu), /scan (sensor_msgs/LaserScan, 0 rad = front),
         /low_obstacles (PointCloud2 in odom, from depth_scan), /odom (nav_msgs/Odometry)
Outputs  /controller/cmd_vel (Twist), /drive/status (String, JSON),
         /ros_robot_controller/pwm_servo/set_state (steering, step 7)

Known limits
    - No wheel encoders, so speed itself cannot be closed-loop controlled.
    - The vendor clips steering at +-40 degrees; a PID asking for more just
      saturates (the output limit keeps the integral from winding up).
    - The collision guard is a last resort, not obstacle avoidance: it only
      stops, it never steers.
    - The low-obstacle guard knows only what the camera has seen: nothing low
      behind the robot unless it drove past it. Unlike the lidar, a camera
      that goes silent does not stop the robot.
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from ros_robot_controller_msgs.msg import PWMServoState, SetPWMServoState


def clamp(value, limit):
    """Limit value to -limit..+limit."""
    return max(-limit, min(limit, value))


def wrap(angle):
    """Wrap an angle into -pi..pi (so the error 359 deg becomes -1 deg)."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    """Yaw (rotation about the vertical axis) of a quaternion, radians."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Pid:
    """A textbook PID with integral clamping and an output limit.

    output = kp * e + ki * integral(e dt) + kd * de/dt
    - Integral clamp (i_limit): the integral term alone can never exceed
      this, which stops "wind-up" when the output saturates for a while.
    - Output limit (out_limit): the whole correction is clipped.
    - The derivative can be given directly (derivative=...), e.g. the
      gyro rate, which is smoother than differencing a noisy error.
    """

    def __init__(self, kp, ki, kd, i_limit, out_limit):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit, self.out_limit = i_limit, out_limit
        self.reset()

    def reset(self):
        """Forget the integral and the last error (call when re-engaging)."""
        self.integral = 0.0
        self.last_error = None

    def step(self, error, dt, derivative=None):
        """Advance one step of length dt seconds and return the output."""
        if derivative is None:
            derivative = 0.0 if self.last_error is None else (error - self.last_error) / dt
        self.last_error = error
        if self.ki > 0.0:
            # store the integral already multiplied by ki, so the clamp is
            # in output units (rad/s) whatever ki is
            self.integral = clamp(self.integral + self.ki * error * dt, self.i_limit)
        out = self.kp * error + self.integral + self.kd * derivative
        return clamp(out, self.out_limit)


class DriveController(Node):
    """ROS node: see the module docstring."""

    def __init__(self):
        super().__init__('drive_controller')
        p = self.declare_parameter
        self.rate = p('rate', 20.0).value                       # Hz
        self.watchdog_timeout = p('watchdog_timeout', 0.5).value  # s
        self.max_speed = p('max_speed', 0.35).value             # m/s
        self.max_yaw_rate = p('max_yaw_rate', 1.5).value        # rad/s
        self.wheelbase = p('wheelbase', 0.145).value            # m, vendor value
        self.steer_trim = math.radians(p('steer_trim_deg', 0.0).value)
        self.steer_servo_id = p('steer_servo_id', 1).value      # 0 = leave it to the vendor
        self.steer_centre = p('steer_servo_centre', 1500).value  # pulse, wheels straight
        self.steer_limit = math.radians(p('steer_limit_deg', 40.0).value)
        self.steer_gain = p('steer_gain', 1.0).value             # actual / asked angle
        self.centre_on_start = p('steer_centre_on_start', True).value
        self.mode = p('mode', 'heading').value                  # off | heading | yaw_rate
        self.min_pid_speed = p('min_pid_speed', 0.04).value     # m/s
        self.imu_timeout = p('imu_timeout', 0.3).value          # s
        self.stop_distance = p('stop_distance', 0.20).value     # m from the lidar, 0 = guard off
        self.guard_cone = math.radians(p('guard_cone_deg', 25.0).value)
        self.scan_timeout = p('scan_timeout', 0.5).value        # s
        self.gyro_alpha = p('gyro_filter_alpha', 0.3).value     # 0..1, 1 = no filtering
        self.low_stop = p('low_stop_distance', 0.08).value      # m from the bumper, 0 = guard off
        self.low = np.empty((0, 2))  # low things the camera saw, x, y in odom
        self.pose = None             # (x, y, yaw) in odom
        self.heading_pid = Pid(p('heading_kp', 2.0).value, p('heading_ki', 0.8).value,
                               p('heading_kd', 0.15).value, p('heading_i_limit', 0.3).value,
                               p('heading_out_limit', 0.8).value)
        self.rate_pid = Pid(p('rate_kp', 0.6).value, p('rate_ki', 1.5).value,
                            p('rate_kd', 0.0).value, p('rate_i_limit', 0.5).value,
                            p('rate_out_limit', 0.8).value)

        self.inputs = {'manual': (None, 0.0), 'nav': (None, 0.0)}   # name: (Twist, time)
        self.estop = False
        self.yaw = None
        self.gyro_z = 0.0
        self.imu_time = 0.0
        self.scan = None
        self.scan_time = 0.0
        self.target_yaw = None       # heading-hold target; None = not holding
        self.last_tick = time.monotonic()
        self.was_stopped = True
        self.stop_count = 0          # zero commands sent since stopping
        self.last_stop_send = 0.0
        self.last_pulse = None       # last steering pulse sent
        self.last_pulse_time = 0.0

        # Let a few settings change while running, for side-by-side tests:
        #   ros2 param set /drive_controller mode off|heading|yaw_rate
        #   ros2 param set /drive_controller steer_trim_deg -7.0
        self.add_on_set_parameters_callback(self.on_params)

        self.create_subscription(Twist, 'cmd_vel_manual', self.on_input('manual'), 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self.on_input('nav'), 10)
        self.create_subscription(Bool, 'estop', self.on_estop, 10)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(PointCloud2, 'low_obstacles', self.on_low, 10)
        self.cmd_pub = self.create_publisher(Twist, 'controller/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'drive/status', 10)
        self.servo_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.centring_step = 0
        if self.steer_servo_id > 0 and self.centre_on_start:
            self.centring_timer = self.create_timer(0.5, self.centre_from_left)
        self.get_logger().info(f'drive_controller up: mode={self.mode}, '
                               f'trim={math.degrees(self.steer_trim):.1f} deg, '
                               f'guard={self.stop_distance} m, '
                               f'steering servo={self.steer_servo_id}')

    def on_params(self, params):
        """Apply live changes to mode and steer_trim_deg; others need a restart."""
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'mode':
                if prm.value not in ('off', 'heading', 'yaw_rate'):
                    return SetParametersResult(successful=False, reason='off, heading or yaw_rate')
                self.mode = prm.value
                self.target_yaw = None
                self.heading_pid.reset()
                self.rate_pid.reset()
            elif prm.name == 'steer_trim_deg':
                self.steer_trim = math.radians(prm.value)
            elif prm.name == 'steer_servo_centre':
                self.steer_centre = int(prm.value)
                self.last_pulse = None
            elif prm.name == 'steer_gain':
                self.steer_gain = float(prm.value)
                self.last_pulse = None
            self.get_logger().info(f'{prm.name} set to {prm.value}')
        return SetParametersResult(successful=True)

    # ---- callbacks: only store the newest data, all decisions are in tick() ----
    def on_input(self, name):
        """Make a callback that stores the newest Twist from one source."""
        def callback(msg):
            self.inputs[name] = (msg, time.monotonic())
        return callback

    def on_estop(self, msg):
        """True latches the stop; False releases it."""
        if msg.data != self.estop:
            self.get_logger().warn('E-STOP ON' if msg.data else 'e-stop released')
        self.estop = msg.data

    def on_imu(self, msg):
        """Keep the IMU yaw and a low-pass filtered gyro z (turn rate)."""
        self.yaw = yaw_from_quaternion(msg.orientation)
        # first-order low-pass: new = a * sample + (1 - a) * old
        self.gyro_z += self.gyro_alpha * (msg.angular_velocity.z - self.gyro_z)
        self.imu_time = time.monotonic()

    def on_scan(self, msg):
        """Keep the newest lidar scan for the collision guard."""
        self.scan = msg
        self.scan_time = time.monotonic()

    def on_odom(self, msg):
        """Keep the pose; a jump (odometry reset) makes remembered places wrong."""
        p = msg.pose.pose.position
        if self.pose is not None and math.dist((p.x, p.y), self.pose[:2]) > 0.3:
            self.low = np.empty((0, 2))
        self.pose = (p.x, p.y, yaw_from_quaternion(msg.pose.pose.orientation))

    def on_low(self, msg):
        """Keep the spots seen in 3 or more pictures (kind 2), not the assumed ones."""
        pts = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(-1, 4)
        self.low = pts[pts[:, 3] > 1.5, :2].astype(float)

    # ---- helpers ----
    def low_gap(self, forward, reach, half_width=0.1075, front=0.11, back=0.105):
        """Bumper to the nearest low thing in the strip ahead (or behind), or None.

        The strip is the robot's outline as in config/nav2.yaml, 2 cm wider each side.
        """
        if self.pose is None or len(self.low) == 0:
            return None
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        d = self.low - np.array(self.pose[:2])
        ahead, left = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        gap = ahead - front if forward else -ahead - back
        # -0.05: a point just under the bumper still counts
        hit = gap[(np.abs(left) <= half_width) & (gap > -0.05) & (gap < reach)]
        return float(hit.min()) if hit.size else None

    def nearest_in_cone(self, centre):
        """Nearest lidar range within guard_cone of the angle `centre` (rad)."""
        s = self.scan
        nearest = math.inf
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < max(s.range_min, 0.05):
                continue
            if abs(wrap(s.angle_min + i * s.angle_increment - centre)) <= self.guard_cone:
                nearest = min(nearest, r)
        return nearest

    def add_trim(self, v, w):
        """Add the fixed steering trim, working in steering angle.

        The vendor turns (v, w) into a steering angle delta = atan(L w / v).
        To add a trim angle we go the same way and back again:
            delta = atan(L w / v) + trim ;  w' = v tan(delta) / L
        With v = 0 there is no steering to trim.
        """
        if abs(v) < 1e-3 or self.steer_trim == 0.0:
            return w
        delta = math.atan(self.wheelbase * w / v) + self.steer_trim
        delta = clamp(delta, math.radians(40.0))        # vendor limit
        return v * math.tan(delta) / self.wheelbase

    def publish(self, v, w, state, extra=None, send=True):
        """Send the command (unless send is False) and a status line."""
        if send:
            cmd = Twist()
            cmd.linear.x = float(v)
            cmd.angular.z = float(w)
            self.cmd_pub.publish(cmd)
            self.steer(v, w)
        status = {'state': state, 'v': round(v, 3), 'w': round(w, 3), 'mode': self.mode,
                  'estop': self.estop}
        if extra:
            status.update(extra)
        self.status_pub.publish(String(data=json.dumps(status)))

    def steer(self, v, w):
        """Step 7: send the steering servo the vendor's angle for (v, w)."""
        if self.steer_servo_id <= 0 or abs(v) < 1e-8:
            return                                  # stopped: leave the wheels
        delta = math.atan(self.wheelbase * w / v) / self.steer_gain if w != 0.0 else 0.0
        delta = clamp(delta, self.steer_limit)
        pulse = int(round(self.steer_centre + 2000.0 * math.degrees(delta) / 180.0))
        now = time.monotonic()
        # send on a change, and twice a second anyway, to spare the serial line
        if pulse == self.last_pulse and now - self.last_pulse_time < 0.5:
            return
        self.send_pulse(pulse)

    def send_pulse(self, pulse, duration=0.02):
        """Send one position to the steering servo."""
        servo = PWMServoState()
        servo.id = [int(self.steer_servo_id)]
        servo.position = [int(pulse)]
        msg = SetPWMServoState()
        msg.state = [servo]
        msg.duration = float(duration)
        self.servo_pub.publish(msg)
        self.last_pulse, self.last_pulse_time = int(pulse), time.monotonic()

    def centre_from_left(self):
        """Start-up: once the board driver listens, go left, then to centre."""
        if self.servo_pub.get_subscription_count() == 0:
            return                                  # board driver not up yet
        if self.centring_step == 0:
            self.send_pulse(self.steer_centre + 200, 0.3)
        elif self.centring_step == 2:               # 1 s later
            self.send_pulse(self.steer_centre, 0.3)
            self.get_logger().info(f'steering centred from the left at {self.steer_centre}')
            self.centring_timer.cancel()
        self.centring_step += 1

    def stop(self, state):
        """Zero speed, centred steering, and forget the PID state."""
        self.target_yaw = None
        self.heading_pid.reset()
        self.rate_pid.reset()
        # While stopped, repeat the zero command 5 times after stopping and
        # then twice a second: enough to hold the stop, without flooding the
        # motor board's serial line with identical commands.
        now = time.monotonic()
        if not self.was_stopped:
            self.stop_count = 0
        self.was_stopped = True
        send = self.stop_count < 5 or now - self.last_stop_send > 0.5
        if send:
            self.stop_count += 1
            self.last_stop_send = now
        self.publish(0.0, 0.0, state, send=send)

    # ---- the control loop ----
    def tick(self):
        """One control step; see the module docstring for the order."""
        now = time.monotonic()
        dt = max(1e-3, now - self.last_tick)
        self.last_tick = now

        if self.estop:
            return self.stop('estop')

        # 1. choose the input: fresh manual beats fresh nav
        source, cmd = None, None
        for name in ('manual', 'nav'):
            msg, t = self.inputs[name]
            if msg is not None and now - t < self.watchdog_timeout:
                source, cmd = name, msg
                break
        if cmd is None:
            return self.stop('idle (watchdog)')

        v = clamp(cmd.linear.x, self.max_speed)
        w = clamp(cmd.angular.z, self.max_yaw_rate)
        if abs(v) < 1e-3:
            # a car-like robot cannot turn on the spot: no speed, no command
            return self.stop(f'{source}: zero speed')

        # 2. collision guard
        if self.stop_distance > 0.0:
            if self.scan is None or now - self.scan_time > self.scan_timeout:
                return self.stop('no lidar')
            ahead = self.nearest_in_cone(0.0 if v > 0 else math.pi)
            if ahead < self.stop_distance:
                return self.stop(f'blocked {ahead:.2f} m')

        if self.low_stop > 0.0:
            # reach grows with speed (0.4 s) to cover the time it takes to stop
            gap = self.low_gap(v > 0, self.low_stop + 0.4 * abs(v))
            if gap is not None:
                return self.stop(f'blocked low {max(gap, 0.0):.2f} m')

        # 3/4. heading correction
        imu_ok = self.yaw is not None and now - self.imu_time < self.imu_timeout
        pid_on = imu_ok and abs(v) >= self.min_pid_speed
        correction = 0.0
        extra = {}
        if self.mode == 'heading' and pid_on and w == 0.0:
            if self.target_yaw is None:            # straight driving just began
                self.target_yaw = self.yaw
                self.heading_pid.reset()
            error = wrap(self.target_yaw - self.yaw)
            # derivative of the error = -(turn rate), taken from the gyro
            correction = self.heading_pid.step(error, dt, derivative=-self.gyro_z)
            extra = {'heading_error_deg': round(math.degrees(error), 2)}
        elif self.mode == 'yaw_rate' and pid_on:
            self.target_yaw = None
            error = w - self.gyro_z
            correction = self.rate_pid.step(error, dt)
            extra = {'rate_error': round(error, 3)}
        else:
            self.target_yaw = None                 # turning or PID paused: let go
            self.heading_pid.reset()
            self.rate_pid.reset()

        w_out = clamp(w + correction, self.max_yaw_rate)
        # 5. trim, then 6. publish
        w_out = self.add_trim(v, w_out)
        self.was_stopped = False
        extra['correction'] = round(correction, 3)
        self.publish(v, w_out, f'{source}', extra)


def main():
    rclpy.init()
    node = DriveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # leave the robot stopped whatever happened
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
