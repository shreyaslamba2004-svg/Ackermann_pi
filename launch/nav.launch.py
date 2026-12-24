"""Navigation in a saved map (piece 8): localisation plus Nav2.

Runs beside the start-up (my_bringup.launch.py), which already provides the
chassis, sensors, EKF, lidar odometry and drive_controller. This adds:
    slam_toolbox in localisation mode, with the saved map   -> /map, map -> odom
    Nav2: planner_server (Smac Hybrid-A*), controller_server (Regulated Pure
          Pursuit), behavior_server (back up, wait), bt_navigator
    nav_start: runs Nav2's lifecycle manager, which starts them in order, and
          tries again if that gets stuck ("Nav2 is ready" in the log = done)
Settings: config/nav2.yaml and the behaviour tree config/nav_to_pose_ackermann.xml.

Nav2's speed commands go to /cmd_vel_nav, so they pass through drive_controller
(e-stop, watchdog, collision guard; a manual command always wins).

Put the robot on the map's start marks first (localisation assumes it starts
where the map was started), then, inside the container:
    ros2 launch ackermann_pi nav.launch.py map:=/home/ubuntu/maps/lap2
Goals: right-click and drag in robot_gui.py (or publish /goal_pose).
Arguments: map (saved pose graph, no extension), localization (true/false:
false if slam_toolbox is already running, e.g. while mapping or when only
Nav2 is restarted).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SERVERS = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']


def generate_launch_description():
    share = get_package_share_directory('ackermann_pi')
    params = os.path.join(share, 'config', 'nav2.yaml')
    tree = os.path.join(share, 'config', 'nav_to_pose_ackermann.xml')
    # every Nav2 server publishes speed on cmd_vel by default; send it to drive_controller
    to_gate = [('cmd_vel', 'cmd_vel_nav')]

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam.launch.py')),
        launch_arguments={'mode': 'localization', 'map': LaunchConfiguration('map')}.items(),
        condition=IfCondition(LaunchConfiguration('localization')))

    nodes = [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params], remappings=to_gate),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params], remappings=to_gate),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen',
             # Both trees: Nav2's default "through poses" tree needs BT plugins
             # nav2.yaml does not load (it failed to start, 2026-12-19); goals
             # here are single poses, so this tree serves both.
             parameters=[params, {'default_nav_to_pose_bt_xml': tree,
                                  'default_nav_through_poses_bt_xml': tree}]),
        Node(package='ackermann_pi', executable='nav_start.py', name='nav_start',
             output='screen', parameters=[{'node_names': SERVERS, 'bond_timeout': 10.0}]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='/home/ubuntu/maps/lap2',
                              description='saved pose graph, no extension'),
        DeclareLaunchArgument('localization', default_value='true',
                              description='start slam_toolbox localisation with the map'),
        localization,
        *nodes,
    ])
