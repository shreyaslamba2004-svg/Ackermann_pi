#!/bin/bash
# Save the map slam_toolbox is building, in two forms, to ~/maps/NAME.*
#
#   NAME.pgm + NAME.yaml        the picture and its scale/origin, for Nav2's
#                               map_server and for looking at
#   NAME.posegraph + NAME.data  slam_toolbox's own record (every scan and
#                               where it was taken), for localisation in this
#                               map (launch/slam.launch.py mode:=localization)
#                               or for continuing the map later
#
# Maps of the home never go into the public repository: ~/maps is outside it.
#
# Run inside the container while slam.launch.py is mapping:
#   ros2 run ackermann_pi save_map.sh room3
set -e
NAME=${1:?usage: save_map.sh NAME}
DIR=/home/ubuntu/maps
mkdir -p "$DIR"

# save_map_timeout: the Pi can be too busy to deliver the map within the
# default 2 s (seen 2026-12-07: "Failed to spin map subscription").
ros2 run nav2_map_server map_saver_cli -f "$DIR/$NAME" --ros-args \
    -p map_subscribe_transient_local:=true -p save_map_timeout:=20.0

ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: $DIR/$NAME}"

ls -l "$DIR/$NAME".*
