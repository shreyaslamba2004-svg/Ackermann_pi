#!/usr/bin/env python3
"""Robot GUI as a desktop window, run inside the container (no browser needed).

The same view as gui/robot_gui.html, but it talks to ROS directly instead of
through rosbridge, so it needs neither viewer.launch.py nor a browser.

What it shows (one top-down view, redrawn 5 times a second to spare the CPU)
    map    /map from slam_toolbox (grey = free, white = wall, dark = unknown)
    robot  pose from TF: map -> base_footprint (or odom -> base_footprint
           while there is no map), drawn as a yellow box with a heading line
    lidar  /scan, red dots           depth  /depth_scan, blue dots
    path   /plan from Nav2, green     trail  where the robot has been, orange
  and a side panel: drive_controller's state, pose, battery, nearest lidar.

What it can do
    E-STOP button (or Esc): publishes /estop True; Release: /estop False.
    Keyboard driving while the window has focus: HOLD W/A/D (forward,
    left, right) or X/Z/C (backward); letting go stops. Unlike a terminal, a
    window gets real key-release events, so this is hold-to-drive without
    relying on auto-repeat. Commands go to /cmd_vel_manual at 10 Hz, through
    drive_controller (watchdog, collision stop, PID).
    Start here (new map): makes the robot's current spot the new (0, 0, 0):
    stops any slam_toolbox, resets the EKF's odometry with /set_pose, clears
    the view and starts launch/slam.launch.py (mapping) again. Tested
    2026-12-19: a /set_pose to zero holds (the IMU heading does not pull it
    back, robot_localization restarts its relative IMU reference).
    Save map: asks for a name and runs save_map.sh (to ~/maps).
    Navigation goal (piece 8, needs launch/nav.launch.py running): RIGHT-click
    and drag on the map. Where you press is the goal; the drag direction is
    the heading to arrive with (no drag: facing away from the robot). It is
    sent to Nav2's navigate_to_pose action; Cancel goal stops it. Driving by
    keyboard also overrides Nav2 (drive_controller prefers manual commands).
    slam_toolbox started from here keeps running when the window closes, so
    the map is not lost; Start here or a reboot stops it.

Inputs   /map, /tf, /tf_static, /scan, /depth_scan, /plan, /drive/status,
         /ros_robot_controller/battery
Outputs  /estop (std_msgs/Bool), /cmd_vel_manual (geometry_msgs/Twist),
         navigate_to_pose (nav2_msgs/action/NavigateToPose) goals,
         /set_pose (geometry_msgs/PoseWithCovarianceStamped)

Run (inside the container, on the robot's desktop via VNC):
    QT_X11_NO_MITSHM=1 ros2 run ackermann_pi robot_gui.py
(QT_X11_NO_MITSHM=1: the container cannot share memory with the desktop's
X server, so Qt must send pictures the slow way; without it the window is
blank.)
"""
import json
import math
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid, Path
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String, UInt16
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

SPEED = 0.10                      # m/s for keyboard driving
STEER = math.radians(30.0)        # wheel angle for left/right keys
WHEELBASE = 0.145                 # m
KEYS = {QtCore.Qt.Key_W: (1, 0), QtCore.Qt.Key_A: (1, 1), QtCore.Qt.Key_D: (1, -1),
        QtCore.Qt.Key_X: (-1, 0), QtCore.Qt.Key_Z: (-1, 1), QtCore.Qt.Key_C: (-1, -1)}


def yaw_of(q):
    """Yaw of a quaternion, radians."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosSide:
    """Everything ROS: subscriptions store the newest data; publishers for control.

    rclpy spins in its own thread; the Qt window only reads the stored data.
    """

    def __init__(self):
        self.node = rclpy.create_node('robot_gui')
        n = self.node
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, n)
        self.scan = self.depth = self.map = self.path = self.status = None
        self.status_time = 0.0
        self.battery = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        n.create_subscription(LaserScan, '/depth_scan', lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        n.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), latched)
        n.create_subscription(Path, '/plan', lambda m: setattr(self, 'path', m), 1)
        n.create_subscription(String, '/drive/status', self.on_status, 10)
        n.create_subscription(UInt16, '/ros_robot_controller/battery',
                              lambda m: setattr(self, 'battery', m.data / 1000.0), 1)
        self.estop_pub = n.create_publisher(Bool, '/estop', 1)
        self.cmd_pub = n.create_publisher(Twist, '/cmd_vel_manual', 1)
        self.set_pose_pub = n.create_publisher(PoseWithCovarianceStamped, '/set_pose', 10)
        self.nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
        self.goal = None              # (x, y, yaw) in map, while a goal is active
        self.goal_handle = None
        self.nav_text = ''
        # last, once every field a callback touches exists
        threading.Thread(target=self.spin, daemon=True).start()

    def send_goal(self, x, y, yaw):
        """Send a navigation goal (map frame) to Nav2."""
        if not self.nav.server_is_ready():
            self.nav_text = 'Nav2 not running (nav.launch.py)'
            return
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.node.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal, self.nav_text = (x, y, yaw), 'goal sent'

        def feedback(f):
            fb = f.feedback
            self.nav_text = f'{fb.distance_remaining:.2f} m to go, {fb.number_of_recoveries} recoveries'

        def accepted(future):
            h = future.result()
            if not h.accepted:
                self.goal, self.nav_text = None, 'goal REJECTED'
                return
            self.goal_handle = h
            h.get_result_async().add_done_callback(finished)

        def finished(future):
            code = {4: 'goal REACHED', 5: 'goal cancelled', 6: 'goal FAILED'}
            self.nav_text = code.get(future.result().status, f'ended ({future.result().status})')
            self.goal = self.goal_handle = None

        self.nav.send_goal_async(g, feedback_callback=feedback).add_done_callback(accepted)

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.nav_text = 'cancelling'

    def reset_odometry(self):
        """Tell the EKF the robot is at (0, 0) facing 0 in the odom frame, now."""
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'odom'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.orientation.w = 1.0          # yaw 0
        for i in range(6):                       # very sure of it: tiny variances
            m.pose.covariance[i * 7] = 1e-6
        self.set_pose_pub.publish(m)

    def spin(self):
        """Run ROS callbacks until shutdown (quietly, when the window closes)."""
        try:
            rclpy.spin(self.node)
        except Exception:
            pass

    def on_status(self, m):
        self.status = json.loads(m.data)
        self.status_time = time.monotonic()

    def pose(self, frame):
        """(x, y, yaw) of base_footprint in `frame`, or None if TF has no answer."""
        try:
            t = self.tf.lookup_transform(frame, 'base_footprint', Time()).transform
        except Exception:
            return None
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def sensor_pose(self, frame, sensor):
        """(x, y, yaw) of a sensor frame in `frame`, or None."""
        try:
            t = self.tf.lookup_transform(frame, sensor, Time()).transform
        except Exception:
            return None
        return t.translation.x, t.translation.y, yaw_of(t.rotation)


def scan_points(scan, pose):
    """Scan (angle, range) -> list of (x, y) in the view frame, given the sensor's pose."""
    r = np.asarray(scan.ranges, dtype=np.float32)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment + pose[2]
    ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    return np.stack([pose[0] + r[ok] * np.cos(a[ok]), pose[1] + r[ok] * np.sin(a[ok])], axis=1)


class View(QtWidgets.QWidget):
    """The top-down drawing. World x/y in metres; drag to pan, wheel to zoom."""

    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.scale = 100.0           # pixels per metre
        self.centre = [0.0, 0.0]     # world point at the middle of the widget
        self.follow = True
        self.drag = None
        self.goal_drag = None        # (press, now) in world metres while right-dragging
        self.trail = []
        self.map_image = None
        self.map_stamp = None
        self.setMinimumSize(500, 500)

    def to_px(self, x, y):
        """World (x forward/east, y left/north) to widget pixels (y flipped)."""
        return (self.width() / 2 + (x - self.centre[0]) * self.scale,
                self.height() / 2 - (y - self.centre[1]) * self.scale)

    def to_world(self, px, py):
        return (self.centre[0] + (px - self.width() / 2) / self.scale,
                self.centre[1] - (py - self.height() / 2) / self.scale)

    def map_qimage(self, m):
        """OccupancyGrid -> greyscale picture (made once per new map)."""
        d = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        g = np.full(d.shape, 110, np.uint8)
        g[d < 0] = 22            # unknown
        g[(d >= 0) & (d < 20)] = 48   # free
        g[d > 65] = 225          # wall
        g = np.ascontiguousarray(g[::-1])   # grid row 0 is the bottom; picture row 0 the top
        img = QtGui.QImage(g.data, g.shape[1], g.shape[0], g.shape[1], QtGui.QImage.Format_Grayscale8)
        return img.copy()        # copy: the numpy buffer goes away

    def paintEvent(self, event):
        ros, p = self.ros, QtGui.QPainter(self)
        p.fillRect(self.rect(), QtGui.QColor('#0d1014'))
        m = ros.map
        frame = 'map' if m is not None else 'odom'
        robot = ros.pose(frame) or (0.0, 0.0, 0.0)
        if self.follow:
            self.centre = [robot[0], robot[1]]
        if not self.trail or math.hypot(robot[0] - self.trail[-1][0], robot[1] - self.trail[-1][1]) > 0.03:
            self.trail.append(robot[:2])

        if m is not None:
            if m.header.stamp != self.map_stamp:
                self.map_image, self.map_stamp = self.map_qimage(m), m.header.stamp
            res, o = m.info.resolution, m.info.origin.position
            x0, y0 = self.to_px(o.x, o.y + m.info.height * res)
            p.drawImage(QtCore.QRectF(x0, y0, m.info.width * res * self.scale,
                                      m.info.height * res * self.scale), self.map_image)

        p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 18), 1))   # 1 m grid
        half = self.width() / 2 / self.scale
        for k in range(int(self.centre[0] - half) - 1, int(self.centre[0] + half) + 2):
            x, _ = self.to_px(k, 0)
            p.drawLine(QtCore.QPointF(x, 0), QtCore.QPointF(x, self.height()))
        half = self.height() / 2 / self.scale
        for k in range(int(self.centre[1] - half) - 1, int(self.centre[1] + half) + 2):
            _, y = self.to_px(0, k)
            p.drawLine(QtCore.QPointF(0, y), QtCore.QPointF(self.width(), y))

        def polyline(points, colour, width):
            if len(points) < 2:
                return
            p.setPen(QtGui.QPen(QtGui.QColor(colour), width))
            p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(*self.to_px(x, y)) for x, y in points]))

        polyline(self.trail[-3000:], '#c99a3a', 2)
        if ros.path is not None:
            polyline([(q.pose.position.x, q.pose.position.y) for q in ros.path.poses], '#3ecf8e', 3)

        def dots(points, colour, size):
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(QtGui.QColor(colour))
            for x, y in points:
                px, py = self.to_px(x, y)
                p.drawRect(QtCore.QRectF(px - size / 2, py - size / 2, size, size))

        lidar = ros.sensor_pose(frame, 'lidar_frame')
        if lidar is not None:
            if ros.scan is not None:
                dots(scan_points(ros.scan, lidar), '#ff5d5d', 3)
            if ros.depth is not None:
                dots(scan_points(ros.depth, lidar), '#4fd1ff', 4)

        def arrow(x, y, yaw, colour):
            px, py = self.to_px(x, y)
            p.setPen(QtGui.QPen(QtGui.QColor(colour), 3))
            p.setBrush(QtCore.Qt.NoBrush)
            p.drawEllipse(QtCore.QPointF(px, py), 7, 7)
            p.drawLine(QtCore.QPointF(px, py), QtCore.QPointF(px + 30 * math.cos(yaw), py - 30 * math.sin(yaw)))

        if ros.goal is not None:
            arrow(*ros.goal, '#d36bff')
        if self.goal_drag is not None:
            (gx, gy), (hx, hy) = self.goal_drag
            arrow(gx, gy, math.atan2(hy - gy, hx - gx), '#e8b4ff')

        # robot: 21.5 x 17.5 cm box (measured 2026-12-19), the pose is mid-wheelbase
        p.save()
        p.translate(*self.to_px(robot[0], robot[1]))
        p.rotate(-math.degrees(robot[2]))
        s = self.scale
        estop = ros.status is not None and ros.status.get('estop')
        p.setBrush(QtGui.QColor(239, 91, 91, 130) if estop else QtGui.QColor(245, 185, 66, 90))
        p.setPen(QtGui.QPen(QtGui.QColor('#f5b942'), 2))
        p.drawRect(QtCore.QRectF(-0.105 * s, -0.0875 * s, 0.215 * s, 0.175 * s))
        p.drawLine(QtCore.QPointF(0, 0), QtCore.QPointF(0.2 * s, 0))
        p.restore()
        p.end()

    def wheelEvent(self, e):
        self.scale *= 1.15 if e.angleDelta().y() > 0 else 1 / 1.15

    def mousePressEvent(self, e):
        if e.button() == QtCore.Qt.RightButton:
            w = self.to_world(e.x(), e.y())
            self.goal_drag = (w, w)
            return
        self.drag, self.follow = e.pos(), False

    def mouseMoveEvent(self, e):
        if self.goal_drag is not None:
            self.goal_drag = (self.goal_drag[0], self.to_world(e.x(), e.y()))
            self.update()
        elif self.drag is not None:
            d = e.pos() - self.drag
            self.centre[0] -= d.x() / self.scale
            self.centre[1] += d.y() / self.scale
            self.drag = e.pos()

    def mouseReleaseEvent(self, e):
        if e.button() == QtCore.Qt.RightButton and self.goal_drag is not None:
            (gx, gy), (hx, hy) = self.goal_drag
            self.goal_drag = None
            if self.ros.map is None:
                self.ros.nav_text = 'no map: start nav.launch.py first'
                return
            if math.hypot(hx - gx, hy - gy) * self.scale > 8:      # dragged: that heading
                yaw = math.atan2(hy - gy, hx - gx)
            else:                                                  # clicked: face away from the robot
                r = self.ros.pose('map') or (0.0, 0.0, 0.0)
                yaw = math.atan2(gy - r[1], gx - r[0])
            self.ros.send_goal(gx, gy, yaw)
            return
        self.drag = None


class Window(QtWidgets.QWidget):
    """View on the left, buttons and status on the right; keyboard driving."""

    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.held = None                 # entry of KEYS while a drive key is down
        self.setWindowTitle('Robot GUI')
        self.view = View(ros)
        estop = QtWidgets.QPushButton('E-STOP  (Esc)')
        estop.setStyleSheet('background:#b3261e;color:white;font-size:20px;font-weight:bold;padding:14px')
        estop.clicked.connect(lambda: ros.estop_pub.publish(Bool(data=True)))
        release = QtWidgets.QPushButton('Release e-stop')
        release.clicked.connect(lambda: ros.estop_pub.publish(Bool(data=False)))
        follow = QtWidgets.QPushButton('Follow robot')
        follow.clicked.connect(lambda: setattr(self.view, 'follow', True))
        start_here = QtWidgets.QPushButton('Start here (new map)')
        start_here.clicked.connect(self.start_here)
        save = QtWidgets.QPushButton('Save map…')
        save.clicked.connect(self.save_map)
        cancel = QtWidgets.QPushButton('Cancel goal')
        cancel.clicked.connect(ros.cancel_goal)
        self.job_text = ''               # result line of the last start/save
        for b in (estop, release, follow, start_here, save, cancel):
            b.setFocusPolicy(QtCore.Qt.NoFocus)   # keep keys going to the window
        self.info = QtWidgets.QLabel()
        self.info.setTextFormat(QtCore.Qt.RichText)
        self.info.setAlignment(QtCore.Qt.AlignTop)
        side = QtWidgets.QVBoxLayout()
        for w in (estop, release, follow, start_here, save, cancel, self.info):
            side.addWidget(w)
        side.addWidget(QtWidgets.QLabel('Drive: HOLD W A D (forward)\nor X Z C (back); let go = stop.\n'
                                        'Drag to pan, wheel to zoom.\n'
                                        'Right-drag on the map = navigation goal.'))
        layout = QtWidgets.QHBoxLayout(self)
        layout.addWidget(self.view, 3)
        layout.addLayout(side, 1)
        self.resize(1000, 700)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)
        QtCore.QTimer(self, timeout=self.refresh, interval=200).start()   # redraw at 5 Hz
        QtCore.QTimer(self, timeout=self.send_drive, interval=100).start()  # drive at 10 Hz

    def keyPressEvent(self, e):
        if e.key() == QtCore.Qt.Key_Escape:
            self.ros.estop_pub.publish(Bool(data=True))
        elif e.key() in KEYS and not e.isAutoRepeat():
            self.held = KEYS[e.key()]
        elif e.key() in (QtCore.Qt.Key_Space, QtCore.Qt.Key_S):
            self.stop_driving()

    def keyReleaseEvent(self, e):
        # auto-repeat sends release/press pairs; only a real release stops
        if e.key() in KEYS and not e.isAutoRepeat() and self.held == KEYS[e.key()]:
            self.stop_driving()

    def focusOutEvent(self, e):
        self.stop_driving()            # clicking elsewhere must not leave it driving

    def stop_driving(self):
        self.held = None
        self.ros.cmd_pub.publish(Twist())

    def start_here(self):
        """Make the current spot (0, 0, 0) and start a new map from it."""
        self.stop_driving()
        ok = QtWidgets.QMessageBox.question(
            self, 'Start here',
            'Make the robot\'s current spot the new start (0, 0, 0°) and begin a NEW map?\n'
            'Any map not saved yet will be lost. Keep the robot still.')
        if ok != QtWidgets.QMessageBox.Yes:
            return
        # 1. stop the old mapper (and its launch), if any
        subprocess.run(['pkill', '-f', 'slam.launch.py'])
        subprocess.run(['pkill', '-f', 'slam_toolbox'])
        time.sleep(1.0)
        # 2. odometry back to zero here
        self.ros.reset_odometry()
        # 3. forget what the view showed
        self.ros.map = None
        self.ros.path = None
        self.view.trail = []
        self.view.map_image = self.view.map_stamp = None
        self.view.follow = True
        # 4. new mapper, in its own session so it outlives this window
        time.sleep(1.0)
        subprocess.Popen(['ros2', 'launch', 'ackermann_pi', 'slam.launch.py'],
                         stdout=open('/tmp/slam.log', 'w'), stderr=subprocess.STDOUT,
                         start_new_session=True)
        self.job_text = 'New start set; mapping (log in /tmp/slam.log)'

    def save_map(self):
        """Ask for a name and save the map with save_map.sh, without freezing the window."""
        self.stop_driving()
        name, ok = QtWidgets.QInputDialog.getText(self, 'Save map', 'Map name (letters, digits, _):')
        name = ''.join(c for c in name if c.isalnum() or c == '_')
        if not ok or not name:
            return
        self.job_text = f'Saving {name}…'

        def work():
            r = subprocess.run(['ros2', 'run', 'ackermann_pi', 'save_map.sh', name],
                               capture_output=True, text=True)
            self.job_text = (f'Saved ~/maps/{name}' if r.returncode == 0 and f'{name}.posegraph' in r.stdout
                             else f'Saving {name} FAILED (is mapping running?)')
        threading.Thread(target=work, daemon=True).start()

    def send_drive(self):
        """10 Hz while a key is held; nothing otherwise (the watchdog stops it)."""
        if self.held is None:
            return
        t = Twist()
        t.linear.x = self.held[0] * SPEED
        t.angular.z = t.linear.x * math.tan(self.held[1] * STEER) / WHEELBASE
        self.ros.cmd_pub.publish(t)

    def refresh(self):
        ros = self.ros
        s = ros.status if time.monotonic() - ros.status_time < 1.0 else None
        frame = 'map' if ros.map is not None else 'odom'
        pose = ros.pose(frame)

        def nearest(centre):
            if ros.scan is None:
                return '–'
            sc = ros.scan
            r = np.asarray(sc.ranges, dtype=np.float32)
            a = sc.angle_min + np.arange(len(r)) * sc.angle_increment
            off = np.abs(np.arctan2(np.sin(a - centre), np.cos(a - centre)))
            ok = np.isfinite(r) & (r >= sc.range_min) & (off < 0.44)
            return f'{r[ok].min():.2f} m' if ok.any() else '–'

        rows = [
            ('Controller', (f'<b style="color:#ef5b5b">E-STOP</b>' if s and s['estop'] else
                            s['state'] if s else 'no status')),
            ('Command', f"{s['v']:.2f} m/s, {s['w']:.2f} rad/s" if s else '–'),
            ('PID mode', s['mode'] if s else '–'),
            ('Pose (' + frame + ')', f'{pose[0]:.2f}, {pose[1]:.2f} m, {math.degrees(pose[2]):.1f}°' if pose else '–'),
            ('Lidar front / rear', f'{nearest(0.0)} / {nearest(math.pi)}'),
            ('Battery', f'{ros.battery:.2f} V' if ros.battery else '–'),
            ('Map', f'{ros.map.info.width}×{ros.map.info.height} cells' if ros.map else 'none yet'),
            ('Last action', self.job_text or '–'),
            ('Navigation', ros.nav_text or '–'),
        ]
        self.info.setText('<table cellspacing=4>' + ''.join(
            f'<tr><td style="color:#8b95a3">{k}</td><td>{v}</td></tr>' for k, v in rows) + '</table>')
        self.view.update()


def main():
    rclpy.init()
    app = QtWidgets.QApplication(sys.argv)
    ros = RosSide()
    win = Window(ros)
    win.show()
    try:
        app.exec_()
    finally:
        ros.cmd_pub.publish(Twist())     # never leave it driving
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
