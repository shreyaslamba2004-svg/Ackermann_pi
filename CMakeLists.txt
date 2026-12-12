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

# Launch files: installed to share/ackermann_pi/launch, which is where
# "ros2 launch ackermann_pi <file>" looks for them.
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Python programs: installed to lib/ackermann_pi, which is where Node(package=
# 'ackermann_pi', executable=...) and "ros2 run ackermann_pi <name>" look.
# Each must start with "#!/usr/bin/env python3" and be executable.
install(PROGRAMS
  scripts/scan_fix.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
