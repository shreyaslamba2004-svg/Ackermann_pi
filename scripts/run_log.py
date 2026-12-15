#!/usr/bin/env python3
"""Record driving runs and summarise each one, for side-by-side comparisons.

What it does
    Listens all the time. A RUN starts when drive_controller starts moving
    (its /drive/status state becomes 'manual' or 'nav') and ends when it has
    been stopped for 1 s. For each run it writes a CSV to ~/runs/ and prints:
      - duration, the PID mode used,
      - distance and heading change by /odom_raw, /odom and the IMU,
      - straight runs: the largest and final heading error and the average
        PID correction (heading mode), or the yaw-rate error (yaw_rate mode),
      - sideways offset at the end, by /odom (metres to the left of the
        starting line; positive = drifted left). Compare with the tape.

Inputs   /drive/status (std_msgs/String JSON), /imu, /odom_raw, /odom
Outputs  ~/runs/run_<time>_<mode>.csv and a summary line per run

Run (inside the container):  ros2 run ackermann_pi run_log.py
"""
import csv
import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

RUN_DIR = os.path.expanduser('~/runs')
STOP_GAP = 1.0      # s stopped before a run counts as finished


def yaw_of(q):
    """Yaw of a quaternion, radians."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    """Angle into -pi..pi."""
    return math.atan2(math.sin(a), math.cos(a))


class RunLog:
    """Collects rows while a run is on and summarises it at the end."""

    def __init__(self, node):
        self.node = node
        self.latest = {'imu_yaw': None, 'raw': None, 'odom': None}
        self.rows = None            # list of dicts while a run is on
        self.stopped_since = None
        node.create_subscription(String, '/drive/status', self.on_status, 50)
        node.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom_raw', self.on_odom('raw'), 10)
        node.create_subscription(Odometry, '/odom', self.on_odom('odom'), 10)
        os.makedirs(RUN_DIR, exist_ok=True)

    def on_imu(self, m):
        self.latest['imu_yaw'] = yaw_of(m.orientation)

    def on_odom(self, name):
        def cb(m):
            p = m.pose.pose
            self.latest[name] = (p.position.x, p.position.y, yaw_of(p.orientation))
        return cb

    def on_status(self, m):
        """drive_controller sends this every control step (20 Hz)."""
        s = json.loads(m.data)
        moving = abs(s['v']) > 0.0
        now = time.monotonic()
        if moving and self.rows is None:
            self.rows = []
            print(f'run started, mode {s["mode"]}', flush=True)
        if self.rows is None:
            return
        if any(v is None for v in self.latest.values()):
            return
        raw, odom = self.latest['raw'], self.latest['odom']
        self.rows.append({'t': now, 'state': s['state'], 'mode': s['mode'], 'v': s['v'], 'w': s['w'],
                          'heading_error_deg': s.get('heading_error_deg', ''),
                          'rate_error': s.get('rate_error', ''), 'correction': s.get('correction', ''),
                          'imu_yaw': self.latest['imu_yaw'],
                          'raw_x': raw[0], 'raw_y': raw[1], 'raw_yaw': raw[2],
                          'odom_x': odom[0], 'odom_y': odom[1], 'odom_yaw': odom[2]})
        if moving:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now
        elif now - self.stopped_since > STOP_GAP:
            self.finish()

    def finish(self):
        """Write the CSV and print the summary of the run just ended."""
        rows, self.rows, self.stopped_since = self.rows, None, None
        if len(rows) < 5:
            return
        mode = rows[0]['mode']
        name = os.path.join(RUN_DIR, time.strftime('run_%Y%m%d_%H%M%S') + f'_{mode}.csv')
        with open(name, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)

        a, b = rows[0], rows[-1]

        def dist(prefix):
            return math.hypot(b[prefix + '_x'] - a[prefix + '_x'], b[prefix + '_y'] - a[prefix + '_y'])

        def turn(key):
            total = 0.0
            for r0, r1 in zip(rows, rows[1:]):
                total += wrap(r1[key] - r0[key])
            return math.degrees(total)

        # sideways offset from the starting line, in the start's own frame (odom)
        dx, dy = b['odom_x'] - a['odom_x'], b['odom_y'] - a['odom_y']
        side = -math.sin(a['odom_yaw']) * dx + math.cos(a['odom_yaw']) * dy
        errs = [abs(r['heading_error_deg']) for r in rows if r['heading_error_deg'] != '']
        corr = [r['correction'] for r in rows if r['correction'] != '']
        print(f'run done: {rows[-1]["t"] - rows[0]["t"]:.1f} s, mode {mode}\n'
              f'  distance  odom_raw {dist("raw"):.3f} m, odom {dist("odom"):.3f} m\n'
              f'  turned    odom_raw {turn("raw_yaw"):+.1f} deg, odom {turn("odom_yaw"):+.1f} deg, '
              f'imu {turn("imu_yaw"):+.1f} deg\n'
              f'  sideways (odom) {side * 100:+.1f} cm\n'
              + (f'  heading error max {max(errs):.2f} deg, final {errs[-1]:.2f} deg\n' if errs else '')
              + (f'  mean correction {sum(corr) / len(corr):+.3f} rad/s\n' if corr else '')
              + f'  saved {name}', flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node('run_log')
    RunLog(node)
    print('run_log: waiting for runs (Ctrl+C to quit)', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
