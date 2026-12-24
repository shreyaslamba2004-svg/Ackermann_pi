#!/bin/bash
# Boot script for the MentorPi A1. The Pi's systemd service start_node.service
# runs /home/pi/mentorpi/start_node.sh at every boot; this file is my version
# of it. It starts my launch file from this repository's ROS 2 package,
# ackermann_pi, built in the clone in the folder the Pi (/home/pi/docker/tmp)
# and the container (/home/ubuntu/shared) share.
#
# The package must be built first, inside the container:
#   cd ~/shared/Ackermann_pi && colcon build --symlink-install
# If it is not built (or the clone is missing), the check below fails and the
# vendor's full start-up runs instead, so the robot still gets its drivers.
# The check runs inside the container, because the build's links point to
# container paths that do not exist on the Pi itself.
#
# Install on the Pi (the vendor original is kept as start_node.sh.vendor):
#   cp /home/pi/docker/tmp/Ackermann_pi/robot/start_node.sh /home/pi/mentorpi/start_node.sh

CLONE_IN_CONTAINER=/home/ubuntu/shared/Ackermann_pi
MY_SETUP="source ~/.zshrc; source $CLONE_IN_CONTAINER/install/setup.zsh"

# Wait until the Pi's clock is right. It has no battery, so after a long time off
# it starts at an old time and jumps forward once it reaches a time server. When
# that happened with the EKF running (2026-12-23, 2.9 days), the EKF multiplied a
# leftover 1.5 cm/s by the gap and put the robot 3.6 km away. The sync came 65 s
# after boot; with no internet, give up after CLOCK_WAIT seconds and start anyway.
CLOCK_WAIT=90
waited=0
while [ "$(timedatectl show -p NTPSynchronized --value)" != "yes" ] && [ "$waited" -lt "$CLOCK_WAIT" ]; do
    sleep 1
    waited=$((waited + 1))
done
echo "start_node: waited ${waited} s for the clock, synchronised: $(timedatectl show -p NTPSynchronized --value)"

xhost +
docker exec -u ubuntu -w /home/ubuntu MentorPi /bin/zsh -c "~/.stop_ros.sh"

# Basically just checking if the package is built and if ROS can find it
if docker exec -u ubuntu -w /home/ubuntu MentorPi /bin/zsh -c "$MY_SETUP && ros2 pkg prefix ackermann_pi" > /dev/null 2>&1; then
    echo "start_node: starting ackermann_pi my_bringup.launch.py"
    docker exec -u ubuntu -w /home/ubuntu MentorPi /bin/zsh -c "$MY_SETUP; ros2 launch ackermann_pi my_bringup.launch.py"
else
    echo "start_node: package ackermann_pi not built in $CLONE_IN_CONTAINER, starting the vendor start-up"
    docker exec -u ubuntu -w /home/ubuntu MentorPi /bin/zsh -c "source ~/.zshrc; ros2 launch bringup bringup.launch.py"
fi
