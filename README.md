# MentorPi autonomous mobile robot

An autonomous mobile robot on ROS 2 Humble: a Hiwonder MentorPi A1 (car-style steering)
with a Raspberry Pi 5, an LD19 2D lidar and an RGB-D depth camera.

**Status: early.** This repository only holds work I can explain line by line. Pieces
are added one at a time as they are written, tested on the robot and understood.

## Goal

An "understand, map, navigate, recover" loop with no GPS and no cloud services:

- fuse lidar and depth camera into a Nav2 voxel costmap and replan around moving obstacles
- map with slam_toolbox, localise with an EKF (wheel odometry, IMU, lidar)
- offline voice commands with a fast path for STOP
- find a named object with YOLO plus depth
- recovery behaviours with spoken feedback

## What is in here

Nothing yet beyond this page.

## Benchmarks

Not measured yet. Planned: loop-closure drift over a 50 m loop, obstacle detection
latency, voice STOP reaction time, CPU and RAM on the Pi 5.
