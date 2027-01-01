#!/usr/bin/env python3
"""Turn the depth camera's picture into a "virtual lidar scan" of obstacles.

Why
    The lidar sees one flat slice about 16 cm above the floor. Anything lower
    (a shoe, a box) or higher but still in the robot's way (a table edge) is
    invisible to it. The depth camera sees a whole cone in 3D. This node keeps
    only the 3D points that are at a height the robot would hit, and flattens
    them into a LaserScan, which the GUI draws and which Nav2's costmap (piece
    9) can read exactly like the lidar.

How (per depth picture, every `skip`-th one)
    1. Depth image (16-bit, millimetres, 0 = no reading) -> metres, using
       every `step`-th pixel in each direction.
    2. Pinhole model, pixel (u, v) at depth z back to a 3D point in the
       camera's optical frame (x right, y down, z forward):
           x = (u - cx) z / fx,   y = (v - cy) z / fy
       fx, fy, cx, cy come from the camera_info topic.
    3. The camera is tilted by `cam_pitch_deg` (positive = looking down) and
       sits `cam_height` above the floor. Rotate (forward, down) by the tilt:
           forward = z cos(t) - y sin(t)
           height  = cam_height - z sin(t) - y cos(t)
    4. Keep points with min_height < height < max_height and forward in range.
    5. Move to the output frame (the lidar's): x = forward + cam_ahead,
       y = -right. Bin by angle atan2(y, x) into slots of `angle_step_deg`,
       keeping the nearest point per slot.
    6. Drop specks, which would block a clear path in Nav2. A slot counts as
       an obstacle only if at least min_points pixels agree within 8 cm, and
       the picture before showed something within confirm_distance of it.

What a slot says
    a distance   an obstacle, seen in two pictures running
    inf          looked, nothing at robot height: Nav2 may clear old marks
    NaN          cannot tell: a speck, or a picture with almost no depth in
                 it (lens covered, camera fault). Marks and clears nothing.

The memory of low objects (class LowObstacles, output /low_obstacles)
    /depth_scan keeps only the nearest point in each direction, i.e. the front
    of an object, and the camera sees nothing closer than about 0.3 m. On
    2026-12-29 the robot went round a long box and nearly hit its side while
    turning back in. So this node also remembers, on a 5 cm grid in odom:
      seen      every spot where the camera saw something, sides and tops too;
      assumed   the hidden strip behind the front of a LOW object (one the
                lidar looks over), `assume_length` deep, until the camera has
                seen that spot: then what it saw counts.
    Nav2 marks both. drive_controller's guard stops only for seen ones.

Inputs   /ascamera/camera_publisher/depth0/image_raw (sensor_msgs/Image, 16UC1)
         /ascamera/camera_publisher/depth0/camera_info (sensor_msgs/CameraInfo)
         /odom (nav_msgs/Odometry), for the memory
Outputs  /depth_scan (sensor_msgs/LaserScan, frame `frame_id`)
         /low_obstacles (sensor_msgs/PointCloud2, frame odom): x, y, z, kind;
         kind 2 = seen in 3 or more pictures, 1 = in 2, 0 = assumed

Known limits
    - Nothing nearer than about 0.3 m: the camera returns no depth there.
    - The dark glossy floor returns no depth at all (seen 2026-12-06), which
      is harmless here (the floor is filtered out anyway).
    - A 1 degree tilt error moves a point 1.7 cm in height at 1 m, so
      min_height cannot be made very small.
    - The camera's height (2026-12-06), tilt (2026-12-27) and distance ahead of the
      lidar (2026-12-15) are constants measured by hand, not read from TF.
"""
import math
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField

# Depth pictures are big (about 600 kB). With best-effort delivery a picture
# that loses one piece is dropped whole; reliable with a queue of one keeps
# the newest picture coming (measured 2026-12-06).
DEPTH_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=1)


def seconds(stamp):
    """ROS time stamp -> seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class LowObstacles:
    """Where the camera saw something, and what it has not been able to see yet.

    Cells are 5 cm squares in odom, (i, j) = position / CELL rounded. They only
    sort the spots; what is sent out is the measured position inside the cell.
    Sending the cell's centre made objects up to a cell fatter in the costmaps
    (2026-12-29: the robot, beside a box, believed it was touching it).
    A seen cell is forgotten when the camera looks at it again and sees past
    it, when the robot is keep_distance away, or after keep_time. Out of view
    or too near for the camera means: kept. An assumed cell goes when it is
    seen (either way) or when the object it was assumed behind is forgotten.
    """
    CELL = 0.05                     # m
    VIEW_MIN, VIEW_MAX = 0.4, 1.3   # m from the camera where "nothing there" is believed

    def __init__(self, cam_ahead=0.10, assume_length=0.30, keep_time=60.0, keep_distance=1.5):
        self.cam_ahead = cam_ahead       # m, camera ahead of the lidar
        self.assume_length = assume_length
        self.keep_time, self.keep_distance = keep_time, keep_distance
        self.scan_no = 0
        self.clear()

    def clear(self):
        self.seen = {}       # cell: [numbers of the last scans that saw it, first time, last time, (x, y)]
        self.assumed = {}    # cell: (the seen cell it lies behind, (x, y))
        self.free = {}       # cell: when the camera last saw through it

    def cell(self, x, y):
        return round(x / self.CELL), round(y / self.CELL)

    def update(self, pose, spots, low_fronts, ranges, angle_min, step, now):
        """One picture, taken at pose (x, y, yaw) in odom.

        spots       (n, 2) obstacle points, ahead and left of the lidar, m
        low_fronts  (m, 2) the nearest points of low objects among them
        ranges      nearest obstacle point per direction, measured FROM THE CAMERA
                    and only inside its view (inf = none). The lidar's slots will
                    not do: beside the robot they cover ground the camera, 10 cm
                    further forward, does not see.
        """
        self.scan_no += 1
        c, s = math.cos(pose[2]), math.sin(pose[2])

        def to_odom(ahead, left):
            return pose[0] + c * ahead - s * left, pose[1] + s * ahead + c * left

        def to_cell(ahead, left):
            return self.cell(*to_odom(ahead, left))

        cells = {to_cell(a, l): to_odom(a, l) for a, l in spots}
        for k, place in cells.items():
            scans = self.seen.setdefault(k, [[], now, now, place])
            scans[0] = scans[0][-4:] + [self.scan_no]
            scans[2:] = [now, place]
            self.assumed.pop(k, None)

        # what the camera sees through: every cell short of the nearest point in its
        # direction and the directions either side
        ranges = np.asarray(ranges, dtype=float)
        side = np.minimum(np.minimum(ranges[:-2], ranges[1:-1]), ranges[2:])
        for n, r in enumerate(side):
            a = angle_min + (n + 1.5) * step
            for d in np.arange(0.05, min(r - 0.10, self.VIEW_MAX), 0.02):
                k = to_cell(self.cam_ahead + d * math.cos(a), d * math.sin(a))
                if d < self.VIEW_MIN:
                    if k in self.seen:
                        break       # something too near to be seen now: it hides the rest
                elif k not in cells:
                    self.free[k] = now
                    self.seen.pop(k, None)
                    self.assumed.pop(k, None)

        # the hidden strip behind each low front, away from the camera
        for a, l in low_fronts:
            front, d = to_cell(a, l), math.hypot(a - self.cam_ahead, l)
            if front not in self.seen or not self.count(front) >= 2:
                continue
            first = self.seen[front][1]
            for e in np.arange(self.CELL, self.assume_length + 0.001, 0.025):
                place = to_odom(a + (a - self.cam_ahead) * e / d, l * (1 + e / d))
                k = self.cell(*place)
                # seen through since the object appeared: known to be clear
                if k not in self.seen and self.free.get(k, -1.0) < first:
                    self.assumed.setdefault(k, (front, place))

        for k in [k for k, v in self.seen.items() if now - v[2] > self.keep_time
                  or math.dist(pose[:2], (k[0] * self.CELL, k[1] * self.CELL)) > self.keep_distance]:
            del self.seen[k]
        self.assumed = {k: v for k, v in self.assumed.items() if v[0] in self.seen}
        if len(self.free) > 4000:
            self.free = {k: t for k, t in self.free.items() if now - t < self.keep_time}

    def count(self, cell):
        """Pictures the cell was seen in, counting its neighbours'."""
        scans = set()
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                scans.update(self.seen.get((cell[0] + i, cell[1] + j), ((),))[0])
        return len(scans)

    def points(self):
        """Rows of x, y, z, kind for /low_obstacles; a one-off speck is left out,
        also one at the edge of a real object."""
        rows = [(*v[3], 0.1, 2.0 if self.count(k) >= 3 else 1.0)
                for k, v in self.seen.items() if len(v[0]) >= 2]
        rows += [(*v[1], 0.1, 0.0) for v in self.assumed.values()]
        return np.array(rows, dtype=np.float32).reshape(-1, 4)


class DepthScan(Node):
    """ROS node: see the module docstring."""

    def __init__(self):
        super().__init__('depth_scan')
        p = self.declare_parameter
        self.cam_height = p('cam_height', 0.121).value          # m, lens above floor
        # + = looking down. Measured 2026-12-27 from where the walls meet the floor (it was
        # -2.0 on 2026-12-06): the bracket is held by friction only, so measure it again
        # after any knock. Wrong by 9.5 deg, it put things 17 cm too high at 1 m.
        self.cam_pitch = math.radians(p('cam_pitch_deg', 7.5).value)
        # m, camera ahead of the lidar's centre. Measured 2026-12-15 (lidar 1.00 m
        # from a wall, camera about 0.90 m): about 0.10 m. The vendor's robot model
        # says 0.074 m, which made /depth_scan read 3.7 cm short.
        self.cam_ahead = p('cam_ahead', 0.10).value
        self.min_height = p('min_height', 0.03).value           # m
        self.max_height = p('max_height', 0.25).value           # m, robot's height
        self.min_range = p('min_range', 0.15).value             # m
        self.max_range = p('max_range', 2.5).value              # m
        self.step = int(p('step', 4).value)                     # use every step-th pixel
        self.skip = int(p('skip', 3).value)                     # use every skip-th picture
        self.angle_step = math.radians(p('angle_step_deg', 1.0).value)
        self.frame_id = p('frame_id', 'lidar_frame').value
        # fallback intrinsics, read from camera_info on 2026-12-06
        self.fx, self.fy, self.cx, self.cy = 585.2, 584.7, 347.2, 247.4
        self.min_points = int(p('min_points', 4).value)         # pixels that must agree
        self.confirm = p('confirm_distance', 0.12).value        # m, 0 = one picture is enough
        self.min_valid = p('min_valid_fraction', 0.02).value    # of pixels with any depth
        self.last_points = None      # obstacle points of the picture before, (x, y)
        # m; an object whose top is under this is one the lidar (16 cm up) looks over
        self.low_height = p('low_height', 0.15).value
        self.memory = LowObstacles(self.cam_ahead, p('assume_length', 0.30).value)
        self.poses = deque(maxlen=60)                           # (time, (x, y, yaw)) from /odom
        self.count = 0
        self.grid = None             # cached pixel grid (rows, cols) for the current size

        topic = p('depth_topic', '/ascamera/camera_publisher/depth0/image_raw').value
        info = p('info_topic', '/ascamera/camera_publisher/depth0/camera_info').value
        self.create_subscription(Image, topic, self.on_depth, DEPTH_QOS)
        self.create_subscription(CameraInfo, info, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.pub = self.create_publisher(LaserScan, 'depth_scan', qos_profile_sensor_data)
        self.memory_pub = self.create_publisher(PointCloud2, 'low_obstacles', 10)

    def on_info(self, msg):
        """Take the lens intrinsics from camera_info (K = [fx 0 cx; 0 fy cy; 0 0 1])."""
        if msg.k[0] > 0.0:
            self.fx, self.cx, self.fy, self.cy = msg.k[0], msg.k[2], msg.k[4], msg.k[5]

    def on_odom(self, msg):
        """Keep recent poses; a jump (odometry reset) makes remembered places wrong."""
        q, pos = msg.pose.pose.orientation, msg.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.poses and math.dist(self.poses[-1][1][:2], (pos.x, pos.y)) > 0.3:
            self.memory.clear()
            self.poses.clear()
        self.poses.append((seconds(msg.header.stamp), (pos.x, pos.y, yaw)))

    def on_depth(self, msg):
        """Convert one depth picture and publish the scan."""
        self.count += 1
        if self.count % self.skip:
            return
        if msg.encoding not in ('16UC1', 'mono16'):
            self.get_logger().warn(f'unexpected depth encoding {msg.encoding}', once=True)
            return
        depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        d = depth[::self.step, ::self.step].astype(np.float32) / 1000.0
        if self.grid is None or self.grid[0].shape != d.shape:
            self.grid = np.mgrid[0:msg.height:self.step, 0:msg.width:self.step]
        rows, cols = self.grid

        # A pixel on the edge of an object is often a blend of the object and what is
        # behind it, a point in mid-air. Real surfaces agree with two or more neighbours.
        near = 0.02 + 0.02 * d
        agree = np.zeros(d.shape, dtype=np.int8)
        rise, run = np.abs(np.diff(d, axis=0)), np.abs(np.diff(d, axis=1))
        agree[1:] += rise < near[1:]
        agree[:-1] += rise < near[:-1]
        agree[:, 1:] += run < near[:, 1:]
        agree[:, :-1] += run < near[:, :-1]
        valid = (d > 0.0).mean()
        seen = (d > 0.0) & (agree >= 2)
        z = d[seen]
        right = (cols[seen] - self.cx) * z / self.fx       # optical x
        down = (rows[seen] - self.cy) * z / self.fy        # optical y
        t = self.cam_pitch
        forward = z * math.cos(t) - down * math.sin(t)
        height = self.cam_height - z * math.sin(t) - down * math.cos(t)

        keep = ((height > self.min_height) & (height < self.max_height)
                & (forward > self.min_range) & (forward < self.max_range))
        x = forward[keep] + self.cam_ahead
        y = -right[keep]

        # fixed angle slots covering the camera's view (about +-35 degrees)
        half_fov = math.atan2(max(self.cx, msg.width - self.cx), self.fx) + 0.05
        n = int(2 * half_fov / self.angle_step) + 1
        ranges = self.slots(x, y, n, half_fov)
        if valid < self.min_valid:
            ranges[:] = np.nan                     # blind picture: claim nothing

        scan = LaserScan()
        scan.header.stamp = msg.header.stamp      # time the picture was taken
        scan.header.frame_id = self.frame_id
        scan.angle_min = -half_fov
        scan.angle_increment = self.angle_step
        scan.angle_max = -half_fov + (n - 1) * self.angle_step
        scan.range_min = self.min_range
        scan.range_max = self.max_range + self.cam_ahead
        scan.ranges = ranges.tolist()
        self.pub.publish(scan)
        if valid >= self.min_valid:
            self.remember(x, y, height[keep], ranges, scan, msg.width)

    def remember(self, x, y, height, ranges, scan, width):
        """Update the memory with one picture's obstacle points and publish it."""
        if not self.poses:
            return
        now = seconds(scan.header.stamp)
        pose = min(self.poses, key=lambda p: abs(p[0] - now))[1]     # where it was then
        dist = np.hypot(x, y)
        near = dist < 1.5
        # spots: from 5 cm squares holding at least min_points pixels
        cell = LowObstacles.CELL
        points = np.stack([x[near], y[near]], axis=1)
        _, which, count = np.unique(np.round(points / cell), axis=0,
                                    return_inverse=True, return_counts=True)
        which = which.reshape(-1)
        mean = np.stack([np.bincount(which, points[:, i], len(count)) for i in (0, 1)],
                        axis=1) / np.maximum(count, 1)[:, None]
        spots = mean[count >= self.min_points]           # the mean point of each square
        # low fronts: slots where everything near the nearest point is below low_height
        n, step = len(ranges), self.angle_step
        slot = np.clip(((np.arctan2(y, x) - scan.angle_min) / step).astype(int), 0, n - 1)
        front = dist < ranges[slot] + 0.08                           # False for NaN
        top = np.zeros(n)
        np.maximum.at(top, slot[front], height[front])
        i = np.flatnonzero(np.isfinite(ranges) & (ranges < 1.5) & (top > 0) & (top < self.low_height))
        a = scan.angle_min + (i + 0.5) * step
        low_fronts = np.stack([ranges[i] * np.cos(a), ranges[i] * np.sin(a)], axis=1)
        # nearest point per direction from the camera, only where its picture reaches
        lo, hi = -math.atan((width - self.cx) / self.fx), math.atan(self.cx / self.fx)
        view = np.full(int((hi - lo) / step), np.inf)
        k = ((np.arctan2(y, x - self.cam_ahead) - lo) / step).astype(int)
        inside = (k >= 0) & (k < len(view))
        np.minimum.at(view, k[inside], np.hypot(x - self.cam_ahead, y)[inside])
        self.memory.update(pose, spots, low_fronts, view, lo, step, now)

        pts = self.memory.points()
        cloud = PointCloud2()
        cloud.header.stamp = scan.header.stamp
        cloud.header.frame_id = 'odom'
        cloud.height, cloud.width = 1, len(pts)
        cloud.fields = [PointField(name=name, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                        for k, name in enumerate(('x', 'y', 'z', 'kind'))]
        cloud.point_step, cloud.row_step = 16, 16 * len(pts)
        cloud.is_dense = True
        cloud.data = pts.tobytes()
        self.memory_pub.publish(cloud)


    def slots(self, x, y, n, half_fov):
        """Obstacle points -> one range per angle slot (steps 5 and 6)."""
        ranges = np.full(n, np.inf, dtype=np.float32)
        before, self.last_points = self.last_points, None
        if x.size == 0:
            return ranges
        dist = np.hypot(x, y)
        slot = np.clip(((np.arctan2(y, x) + half_fov) / self.angle_step).astype(int), 0, n - 1)
        np.minimum.at(ranges, slot, dist)          # nearest point per slot
        support = np.bincount(slot[dist < ranges[slot] + 0.08], minlength=n)
        ranges[np.isfinite(ranges) & (support < self.min_points)] = np.nan
        # compare with the picture before, as points, so a slot either side matches too
        i = np.flatnonzero(np.isfinite(ranges))
        a = -half_fov + (i + 0.5) * self.angle_step
        now = np.stack([ranges[i] * np.cos(a), ranges[i] * np.sin(a)], axis=1)
        self.last_points = now
        if self.confirm > 0.0 and i.size:
            if before is None or len(before) == 0:
                ranges[i] = np.nan
            else:
                gap = np.hypot(*(now[:, None] - before[None]).transpose(2, 0, 1)).min(axis=1)
                ranges[i[gap > self.confirm]] = np.nan
        return ranges


def main():
    rclpy.init()
    node = DepthScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
