"""Mapping or localisation with slam_toolbox, beside the running start-up.

What it starts
    One slam_toolbox node with config/slam.yaml:
      mode:=mapping       (default) async_slam_toolbox_node builds a new map.
      mode:=localization  localization_slam_toolbox_node loads a saved pose
                          graph (map:=...) and only finds the robot in it.
    It does NOT start the robot's drivers: my_bringup (started at boot)
    already publishes everything slam_toolbox needs.

What slam_toolbox needs and gives
    in : /scan (scan_fix, 450 slots), TF odom -> base_footprint (from the
         vendor's EKF, which fuses commanded speed with the IMU heading),
         TF base_footprint -> lidar_frame (static, from the lidar launch)
    out: /map (nav_msgs/OccupancyGrid), TF map -> odom (the correction that
         makes odometry agree with the map), /pose

Why async: it skips scans when the Pi is busy instead of falling behind.

Run (inside the container, package sourced):
    ros2 launch ackermann_pi slam.launch.py
    ros2 launch ackermann_pi slam.launch.py mode:=localization map:=/home/ubuntu/maps/room2
Save a map while mapping:  ros2 run ackermann_pi save_map.sh room3
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('ackermann_pi'), 'config', 'slam.yaml')
    mode = LaunchConfiguration('mode')
    map_file = LaunchConfiguration('map')

    mapping = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[params, {'mode': 'mapping'}],
        condition=LaunchConfigurationEquals('mode', 'mapping'),
    )

    localization = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        # map_file_name: the saved pose graph, without .posegraph/.data.
        # map_start_at_dock: start where the map was started (the dock pose).
        # Put the robot on the same start mark as when the map was made, or
        # set the pose from the GUI / RViz with /initialpose.
        parameters=[params, {'mode': 'localization',
                             'map_file_name': map_file,
                             'map_start_at_dock': True}],
        condition=LaunchConfigurationEquals('mode', 'localization'),
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping',
                              description='mapping or localization'),
        DeclareLaunchArgument('map', default_value='/home/ubuntu/maps/map',
                              description='saved pose graph (no extension), for localization'),
        mapping,
        localization,
    ])
