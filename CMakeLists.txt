# The Colcon build instruction. This is how colcon builds this package. ament_cmake is the ROS 2 build type that can
# hold both C++ and Python programs, so the language can be chosen per node.
#
# Build it inside the MentorPi container (zsh), in the root of the clone:
#     cd ~/shared/Ackermann_pi
#     colcon build --symlink-install
#     source install/setup.zsh
# With --symlink-install the installed launch files and Python scripts are
# links back to the files in the repository, so after a "git pull" that only
# changes existing Python or launch files there is nothing to rebuild. Build
# again after adding a file, or after changing C++ code or this file.

cmake_minimum_required(VERSION 3.8)
project(ackermann_pi)    # must match <name> in package.xml

find_package(ament_cmake REQUIRED)

# Launch files and settings: installed to share/ackermann_pi/launch and
# share/ackermann_pi/config. "ros2 launch ackermann_pi <file>" looks in
# launch/, and the launch files find their .yaml settings in config/.
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Python programs: installed to lib/ackermann_pi, which is where Node(package=
# 'ackermann_pi', executable=...) and "ros2 run ackermann_pi <name>" look.
# Each must start with "#!/usr/bin/env python3" and be executable.
install(PROGRAMS
  scripts/scan_fix.py
  scripts/odom_check.py
  scripts/drive_controller.py
  scripts/teleop_keys.py
  scripts/scan_check.py
  scripts/depth_scan.py
  scripts/save_map.sh
  scripts/run_log.py
  scripts/robot_gui.py
  scripts/gyro_bias.py
  scripts/odom_prep.py
  scripts/nav_start.py
  scripts/voice_command.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
