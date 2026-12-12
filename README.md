# MentorPi autonomous mobile robot

An autonomous mobile robot on ROS 2 Humble: a Hiwonder MentorPi A1 (car-style steering)
with a Raspberry Pi 5, an LD19 2D lidar and an RGB-D depth camera.

**Status: early.** This repository only holds work I can explain. Pieces
are added one at a time as they are written, tested on the robot and understood.

## Goal

An "understand, map, navigate, recover" loop with no GPS and no cloud services:

- fuse lidar and depth camera into a Nav2 voxel costmap and replan around moving obstacles
- map with slam_toolbox, localise with an EKF (wheel odometry, IMU, lidar)
- offline voice commands with a fast path for STOP
- find a named object with YOLO plus depth
- recovery behaviours with spoken feedback

## What is in here

The repository is one ROS 2 package, `ackermann_pi` (build type `ament_cmake`, so it can
hold Python and C++ nodes).

| Path | What it is |
|---|---|
| `launch/my_bringup.launch.py` | My start-up: chassis driver, lidar, depth camera, `scan_fix` and a ready beep, without the vendor's gamepad and phone-app nodes |
| `launch/viewer.launch.py` | Bridges for a browser viewer, started by hand when needed |
| `scripts/scan_fix.py` | Re-bins each lidar scan into 450 fixed slots, because slam_toolbox rejects scans whose reading count changes (the LD19 sends 446 to 450) |
| `robot/start_node.sh` | Boot script: starts my start-up from this package if it is built, otherwise the vendor's |
| `tools/copy_to_robot.ps1` | Copies files from the laptop into the robot's clone for quick tests |

### What works

| Piece | Since |
|---|---|
| My own start-up instead of the vendor's, booting from this repository | 2026-12-09 |
| The repository as a ROS 2 package, built on the robot with `colcon build` | 2026-12-12 |

### Build and run on the robot

Inside the robot's ROS 2 container (zsh), in the clone:

```
colcon build --symlink-install
source install/setup.zsh
ros2 launch ackermann_pi my_bringup.launch.py
```

## Benchmarks

Not measured yet. Planned: loop-closure drift over a 50 m loop, obstacle detection
latency, voice STOP reaction time, CPU and RAM on the Pi 5.
