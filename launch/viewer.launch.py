"""Bridges for the laptop browser viewer (viewer/robot_view.html).

Not started at boot. Start it by hand when the browser viewer is wanted, inside
the MentorPi container (zsh), with my_bringup already running:
    ros2 launch ~/shared/Ackermann_pi/launch/viewer.launch.py
Stop it with Ctrl+C; the rest of the robot keeps running.

rosbridge (port 9090) sends topics to the browser as text. web_video_server
(port 8080) sends camera pictures as video.
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    # rosbridge's own launch file is XML, which an include of a Python launch
    # source cannot read, so it is started as a command, as typed in a terminal.
    rosbridge = ExecuteProcess(
        cmd=['ros2', 'launch', 'rosbridge_server',
             'rosbridge_websocket_launch.xml'],
        output='screen',
    )

    # web_video_server is a single node, so Node is enough.
    web_video = Node(
        package='web_video_server',
        executable='web_video_server',
        output='screen',
    )

    return LaunchDescription([
        rosbridge,
        web_video,
    ])
