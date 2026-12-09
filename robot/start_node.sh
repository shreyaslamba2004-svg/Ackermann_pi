#!/bin/bash
# Boot script for the MentorPi A1. The Pi's systemd service start_node.service
# runs /home/pi/mentorpi/start_node.sh at every boot; this file is my version
# of it. It starts my launch file from the clone of this repository, in the
# folder the Pi (/home/pi/docker/tmp) and the container (/home/ubuntu/shared)
# share.
#
# If the launch file is missing from the clone (for example the clone was
# deleted or is on a branch without it), it starts the vendor's full start-up
# instead, so the robot still gets its drivers.
#
# Install on the Pi (the vendor original is kept as start_node.sh.vendor):
#   cp /home/pi/docker/tmp/Ackermann_pi/robot/start_node.sh /home/pi/mentorpi/start_node.sh

MY_LAUNCH=launch/my_bringup.launch.py
CLONE_ON_PI=/home/pi/docker/tmp/Ackermann_pi
CLONE_IN_CONTAINER=/home/ubuntu/shared/Ackermann_pi

xhost +
docker exec -u ubuntu -w /home/ubuntu MentorPi /bin/zsh -c "~/.stop_ros.sh"

if [ -f "$CLONE_ON_PI/$MY_LAUNCH" ]; then
    echo "start_node: starting $CLONE_IN_CONTAINER/$MY_LAUNCH"
    docker exec -u ubuntu -w /home/ubuntu MentorPi /bin/zsh -c "source ~/.zshrc; ros2 launch $CLONE_IN_CONTAINER/$MY_LAUNCH"
else
    echo "start_node: $CLONE_ON_PI/$MY_LAUNCH not found, starting the vendor start-up"
    docker exec -u ubuntu -w /home/ubuntu MentorPi /bin/zsh -c "source ~/.zshrc; ros2 launch bringup bringup.launch.py"
fi
