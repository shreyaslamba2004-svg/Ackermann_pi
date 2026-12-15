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

Inputs   /ascamera/camera_publisher/depth0/image_raw (sensor_msgs/Image, 16UC1)
         /ascamera/camera_publisher/depth0/camera_info (sensor_msgs/CameraInfo)
Outputs  /depth_scan (sensor_msgs/LaserScan, frame `frame_id`)

Known limits
    - Nothing nearer than about 0.3 m: the camera returns no depth there.
    - The dark glossy floor returns no depth at all (seen 2026-12-06), which
      is harmless here (the floor is filtered out anyway).
    - A 1 degree tilt error moves a point 1.7 cm in height at 1 m, so
      min_height cannot be made very small.
    - The camera's height and tilt (2026-12-06) and its distance ahead of the
      lidar (2026-12-15) are constants measured by hand, not read from TF.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan

# Depth pictures are big (about 600 kB). With best-effort delivery a picture
# that loses one piece is dropped whole; reliable with a queue of one keeps
# the newest picture coming (measured 2026-12-06).
DEPTH_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=1)


class DepthScan(Node):
    """ROS node: see the module docstring."""

    def __init__(self):
        super().__init__('depth_scan')
        p = self.declare_parameter
        self.cam_height = p('cam_height', 0.121).value          # m, lens above floor
        self.cam_pitch = math.radians(p('cam_pitch_deg', -2.0).value)  # + = looking down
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
        self.count = 0
        self.grid = None             # cached pixel grid (rows, cols) for the current size

        topic = p('depth_topic', '/ascamera/camera_publisher/depth0/image_raw').value
        info = p('info_topic', '/ascamera/camera_publisher/depth0/camera_info').value
        self.create_subscription(Image, topic, self.on_depth, DEPTH_QOS)
        self.create_subscription(CameraInfo, info, self.on_info, qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, 'depth_scan', qos_profile_sensor_data)

    def on_info(self, msg):
        """Take the lens intrinsics from camera_info (K = [fx 0 cx; 0 fy cy; 0 0 1])."""
        if msg.k[0] > 0.0:
            self.fx, self.cx, self.fy, self.cy = msg.k[0], msg.k[2], msg.k[4], msg.k[5]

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

        seen = d > 0.0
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
        ranges = np.full(n, np.inf, dtype=np.float32)
        if x.size:
            angle = np.arctan2(y, x)
            dist = np.hypot(x, y)
            slot = np.clip(((angle + half_fov) / self.angle_step).astype(int), 0, n - 1)
            np.minimum.at(ranges, slot, dist)      # nearest point per slot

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
