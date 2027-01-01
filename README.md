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
| `launch/my_bringup.launch.py` | My start-up: chassis driver (the vendor's nodes, with `gyro_bias` in the IMU chain), lidar, depth camera, `scan_fix`, `drive_controller`, `depth_scan` and a ready beep, without the vendor's gamepad and phone-app nodes |
| `launch/viewer.launch.py` | Bridges for a browser viewer, started by hand when needed |
| `scripts/drive_controller.py`, `config/drive.yaml` | The one gate every drive command passes through: e-stop, command watchdog, lidar collision stop, a stop for low things the camera saw, speed limits, PID heading hold or yaw-rate control, steering trim, and the steering servo itself (see Steering below). Started at boot |
| `scripts/teleop_keys.py` | Hold-to-drive keyboard control and e-stop key, through `drive_controller` |
| `scripts/odom_check.py` | Live distance and heading change from `/odom_raw`, `/odom` and the IMU, for calibrating against a tape measure |
| `scripts/depth_scan.py` | Turns the depth camera's picture into `/depth_scan`, a lidar-style scan of obstacles 3 to 25 cm high that the lidar's single slice misses, and remembers low objects in `/low_obstacles` (see Low obstacles). Started at boot |
| `scripts/scan_check.py` | Rate, distance and noise of any scan in one direction, for checking against a tape measure |
| `gui/robot_gui.html` | One browser GUI on the laptop: top-down view with map, lidar, depth, planned path and trail layers, robot pose, camera, battery, controller state, an E-STOP button and keyboard driving. Needs `viewer.launch.py` on the robot |
| `scripts/robot_gui.py` | The same GUI as a desktop window, run inside the container (no browser or bridges); hold-to-drive with real key-up events, E-STOP on Esc, "Start here (new map)" (odometry to zero at the current spot and a fresh map) and "Save map"; right-click on the map sends a navigation goal (drag to set the heading) |
| `launch/slam.launch.py`, `config/slam.yaml` | slam_toolbox beside the running start-up: `mode:=mapping` builds a map, `mode:=localization map:=...` finds the robot in a saved one |
| `launch/nav.launch.py`, `config/nav2.yaml` | Nav2 in a saved map (`map:=...`), started by hand: Smac Hybrid-A* plans routes a car can drive (forward and reverse, 0.30 m radius), Regulated Pure Pursuit follows them at up to 0.15 m/s; its commands go through `drive_controller` |
| `scripts/nav_start.py` | Runs Nav2's lifecycle manager for `nav.launch.py` and starts it again if it gets stuck: a lost reply once left Nav2 half started for good. Tested by freezing the manager part-way: ready on the second attempt, about 75 s in all instead of 26 s |
| `scripts/voice_command.py` | Spoken drive commands, recognised on the robot without internet (see Voice below) |
| `config/nav_to_pose_ackermann.xml` | Nav2's behaviour tree for one goal, without the spin recovery a car cannot do: clear the costmaps (then wait 1 s for the low obstacles to come back), back up 15 cm, wait |
| `scripts/save_map.sh` | Saves the current map to `~/maps` (picture for Nav2, pose graph for localisation); maps never go in this repository |
| `scripts/odom_prep.py` | Gives the EKF's two speed sources honest uncertainties: the commanded speed (`/odom_raw` → `/odom_cmd`) and the lidar speed from rf2o (`/odom_rf2o` → `/odom_lidar`, worked out from rf2o's poses and corrected for its backwards view of the 0–360° scan); `my_bringup.launch.py` starts it with rf2o (`lidar_odom:=false` restores the vendor's EKF inputs). While the robot is parked it reports exactly zero speed, so the position does not creep |
| `scripts/gyro_bias.py` | Learns the gyro's bias whenever the robot is parked (zero command and no rotation seen) and removes it before the IMU filter; wired in by `my_bringup.launch.py` (`imu_bias_fix:=false` restores the vendor IMU chain) |
| `scripts/run_log.py` | Records each drive run to CSV and prints a summary (distance, heading change, PID error), for comparing settings |
| `scripts/scan_fix.py` | Re-bins each lidar scan into 450 fixed slots, because slam_toolbox rejects scans whose reading count changes (the LD19 sends 446 to 450) |
| `robot/start_node.sh` | Boot script: waits for the Pi's clock to synchronise (up to 90 s), then starts my start-up from this package if it is built, otherwise the vendor's |
| `tools/copy_to_robot.ps1` | Copies files from the laptop into the robot's clone for quick tests |

### What works

| Piece | Since |
|---|---|
| My own start-up instead of the vendor's, booting from this repository | 2026-12-09 |
| The repository as a ROS 2 package, built on the robot with `colcon build` | 2026-12-12 |
| Odometry measuring tools; the EKF's `/odom` checked against a 2 m taped run | 2026-12-15 |
| Driving through `drive_controller`: e-stop, watchdog, collision stop, PID heading hold and yaw-rate control | 2026-12-15 |
| Lidar and depth camera checked against a tape measure; browser GUI with lidar and depth layers | 2026-12-15 |
| Mapping with slam_toolbox, map saving, desktop GUI with the map layer | 2026-12-15 |
| Gyro bias removed while parked: heading drift from up to 9°/min to about 0.1°/min | 2026-12-19 |
| Localisation in a saved map: back on the start marks within 4 cm and 1° | 2026-12-19 |
| Lidar odometry (rf2o) fused into the EKF: 2 m runs within 1%, and no false motion with the wheels in the air | 2026-12-19 |
| Front-wheel steering (see Steering below) | 2026-12-20 |
| Nav2 goals in a saved map, picked on the desktop GUI: first 9 of 9 completed goals reached, up to 2 m and through a room opening | 2026-12-24 |
| Position stays put while parked, and survives the clock correction at boot | 2026-12-24 |
| Spoken commands, offline: "robot, drive one meter forward" | 2026-12-27 |
| Driving round a box 10 cm high and about 50 cm long that the lidar cannot see: 1.9 m goal reached in 15 s, at least 6 cm from it by the robot's own map | 2027-01-01 |

### Build and run on the robot

Inside the robot's ROS 2 container (zsh), in the clone:

```
colcon build --symlink-install
source install/setup.zsh
ros2 launch ackermann_pi my_bringup.launch.py
```

## Steering

Until 2026-12-20 the front wheels never turned. The vendor driver steers PWM servo 3,
but on this robot the servo is plugged into header S3, which the board calls servo 1, and
the plug had also been the wrong way round. Every turn came from the vendor's rear-wheel
speed difference alone, about a fifth of the turn asked for. `drive_controller` now
sends the steering angle to servo 1 itself (`steer_servo_id`), with the centre pulse
(`steer_servo_centre`, 1520) and a gain for how far the wheels really turn
(`steer_gain`, 0.73) measured on the floor. Settings and benchmarks below dated before
2026-12-20 were taken without steering.

Steering test (`steer_test`): 2 s legs at 0.12 m/s, about 0.22 m each, heading hold off;
yaw change from the EKF. The bicycle model expects about ±31° for 20° of steering over
0.22 m.

| Leg | Servo not connected | Servo 1, centre 1500, no gain | Servo 1, centre 1520, gain 0.73 (3 runs) |
|---|---|---|---|
| Forward left 20° | +6.4° | +20.5° | +30.4 to +31.0° |
| Reverse left 20° | −3.8° | −19.3° | −28.8 to −30.0° |
| Forward right 20° | −5.9° | −26.7° | −30.2 to −31.2° |
| Reverse right 20° | +0.9° | +23.2° | +28.5 to +29.6° |
| Forward straight | +3.9° | −0.2° | +0.9 to −2.8° |
| Reverse straight | −1.8° | −0.5° | −1.7 to +3.5° |

The straight legs vary by a few degrees because the steering has about 2.5° of backlash:
"straight" ends a little left or right depending on the side the wheels came from. The
heading hold corrects for that while driving.

## Low obstacles

The lidar sees one slice 16 cm above the floor, so a shoe or a low box does not exist for
it. The depth camera sees them, but only ahead and not closer than about 0.3 m, so
`depth_scan` remembers them while the robot drives past:

- **Seen:** every spot where the camera saw something, sides and top included, forgotten
  when the camera looks again and sees past it, 1.5 m away, or after 60 s.
- **Assumed:** the camera cannot see how long an object is from its front, so 30 cm behind
  the front of a low object counts as blocked until the camera has seen that spot.

Nav2 plans round both. The emergency stop in `drive_controller` (8 cm from the bumper,
`low_stop_distance`) uses only what was really seen. The memory is sent again about 3 times
a second, so it also survives Nav2 clearing its costmaps. The planner keeps 3 cm around the
robot (`footprint_padding`).

Limits: nothing watches the sides for low things that appear there; things under 3 cm
(cables) are ignored; the camera's tilt (`cam_pitch_deg`, 7.5° down) must be measured again
if the camera is knocked.

## Voice

`ros2 run ackermann_pi voice_command.py` listens to the robot's USB microphone. Say
"robot, drive one meter forward" (or go / move, back / backward, half to two metres) or
"stop". Add `--ros-args -p text:=true` to type the commands instead.

Vosk turns sound into words on the Pi, choosing only from the command phrases; a fixed
pattern then accepts a complete command or nothing, and `/odom` decides when the distance
is covered. There is no LLM. Drives go through `drive_controller`, so the e-stop, watchdog
and collision guard apply. The voice "stop" is a convenience, not a safety stop.

Setup, in the container: `pip3 install --user vosk`, and unpack
[vosk-model-small-en-us-0.15](https://alphacephei.com/vosk/models) in `~/vosk`.

| Test | Result |
|---|---|
| Computer-spoken sentences (2 voices, 16 sentences, half of which must not drive) | 32 of 32 right; 31 of 32 with added hiss |
| Processor time, with nothing else recognising | 0.05 s per second of sound |
| First spoken drives, 1 m forward and 1 m back (2026-12-27) | both ended at 0.99 m by odometry, about 8 s each |

Not yet tested: "stop" over the noise of the motors, and measured recognition rates for a
real speaker.

## Benchmarks

Straight 2 m runs at 0.10 m/s from a taped start mark (2026-12-15, one run per setting
unless shown; offsets measured by hand, roughly ±2 cm):

| Setting | Offset at 2 m | Heading change (IMU) |
|---|---|---|
| Steering trim only (−7°) | 18 and 11 cm left | +6.6° and +2.1° |
| Trim + PID heading hold | 4 cm left | +0.9° (error at most 1.8°) |
| Trim + PID yaw-rate control | 11 cm left | −0.5° |

Both PID modes keep the heading within 1°; the remaining offset is mostly how the robot
was lined up at the start. The vendor's `/odom_raw` reported about −100 to −120° of turn
on every one of these straight runs, because it adds up the commanded turn rate, trim
included; the EKF's `/odom` takes heading from the IMU and is unaffected. The EKF
distance read 1.97 to 2.11 m for the 2 m runs.

Sensors, against a wall 1.00 m from the lidar's centre (10 s each, 2026-12-15):

| Sensor | Rate | Distance | Noise (std) |
|---|---|---|---|
| Lidar (`/scan`) | 10.0 Hz | 0.990 m | 0.6 mm |
| Depth camera as a scan (`/depth_scan`) | 4.1 Hz (3.5 Hz, longest gap 0.8 s, with the browser bridges running) | 0.989 m | 0.3 mm |

The depth scan first read 0.963 m: the vendor's robot model puts the camera 7.4 cm ahead
of the lidar, but measured on the robot it is about 10 cm. With 10 cm it agrees with the
lidar within 2 mm.

Mapping, one lap of a room driven by hand from a taped start mark back to it (2026-12-15):

| | Distance from the start | Heading error |
|---|---|---|
| Odometry alone (EKF) | 7.1 cm | 14.3° |
| slam_toolbox | 2.2 cm | 8.0° (part of it is how the robot was parked) |

7 scans dropped in the whole lap; load average 4.9 on 4 cores.

Lidar odometry (piece 7), 2026-12-19, straight runs at 0.10 m/s on the floor, distance
by tape; and one run with the wheels in the air (robot on its stand, about 6 s of driving):

| | Wheels in the air | Floor, tape 1.96 m |
|---|---|---|
| Command alone (`/odom_raw`) | 0.622 m | 1.892 m (−3.5%) |
| Lidar alone (rf2o) | 0.002 m | 1.942 m (−0.9%) |
| EKF, both fused (`/odom`) | 0.024 m | 1.945 m (−0.8%) |

Before the fixes in `odom_prep.py` the EKF gave 0.275 m in the air (command weighted too
much: it arrives at 50 Hz, the lidar at 10 Hz) and about 1.79 m on the floor (rf2o's speed
had the wrong sign). Earlier floor runs with the command alone were 12% short; the commanded
speed is not the real speed, which is why the lidar is now the main source. Not yet tested:
long featureless corridors, where consecutive scans look alike and rf2o cannot see
movement along the corridor.

Localisation in a saved map (lap2), 2026-12-19, gyro bias fix on: started on the lap's
tape marks, drove about a minute around the room, parked back on the marks.

| | x | y | heading |
|---|---|---|---|
| Map pose at start | −0.017 m | −0.020 m | −0.7° |
| Map pose back on the marks | +0.017 m | −0.025 m | −0.6° |
| Odometry alone, back on the marks | +0.007 m | +0.093 m | – |

Parked afterwards for 60 s: heading drift 0.00°/min and the map pose did not move.
The 3–4 cm left between start and end includes placing the robot on the marks by hand.

First Nav2 goals (piece 8), 2026-12-23, in a saved map of a room and corridor, no
obstacles added. Position from the localisation, not a tape:

| Goal | Result | Time | Notes |
|---|---|---|---|
| 1.05 m ahead | reached | 7 s | forward only |
| 0.86 m back to the start | reached | 17 s | forward and reverse |
| 1.07 m ahead | reached | 7 s | forward only; stopped about 13 cm before the goal |

Six more on 2026-12-24, from the corridor into a room and back, all reached, no recoveries:

| Straight-line distance | Time | Notes |
|---|---|---|
| 2.03 m | 21 s | left turn through the opening into the room |
| 0.37, 0.20 and 0.28 m | 3, <1 and 2 s | short moves beside a wall |
| 0.64 m | 20 s | nearly a half turn in a tight spot, many small forward and reverse moves |
| 1.87 m | 20 s | back out to the start; odometry 1.71 m against 1.75 m by localisation |

One further goal, too close to a wall to plan, was replaced before it ended.

The robot stops as soon as it is within the 15 cm goal tolerance, so it
ends short of the goal by about that much. Not yet tested: obstacles that
are not on the map, longer routes, and enough goals for a success rate. Goals sent before the steering
fix mostly failed.

Position creep while parked, `/odom` over 40 s: 17 mm before, 0.0 mm with `odom_prep`
holding zero (2026-12-23). Replaying the recording with added motion, 0.6 m driven at
0.06 m/s read 0.605 m; a hand push slower than 0.03 m/s goes unseen.

Heading drift while parked (gyro bias), 60 s windows, 2026-12-15 and 2026-12-19:

| IMU chain | Parked heading drift |
|---|---|
| Vendor, cold (5 min after boot) | −1.3°/min |
| Vendor, warm (about 40 min after boot) | about −9°/min |
| `gyro_bias` + the filter's own bias estimation | +0.3 and +0.9°/min |
| `gyro_bias`, filter's estimation off | +0.10 and +0.09°/min; +0.01°/min after a driven loop |

The gyro's bias grows as the board warms up, so `gyro_bias` re-learns it every time the
robot is parked instead of calibrating once.

Still to measure: loop-closure drift over a 50 m loop, obstacle detection
latency, voice STOP reaction time, CPU and RAM on the Pi 5.
