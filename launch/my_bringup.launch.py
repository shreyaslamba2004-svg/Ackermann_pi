"""My own start-up for the MentorPi A1.

Starts only what my programs need: the chassis driver, the two sensors and
scan_fix. It leaves out the vendor's gamepad nodes (joystick_control used a
whole CPU core even with no button pressed), the phone-app nodes (line
following, object tracking, hand gesture, lidar app), init_pose (seen not to
finish on this robot; my programs centre the steering with their first moving
command) and the two bridges for the laptop browser viewer, which now have
their own launch file, launch/viewer.launch.py, to start only when needed.

It reuses the vendor's own launch files by path and does not change them, so
the vendor start-up still works as before.

The robot's boot runs it from the clone of this repository in the folder the
Pi and the container share (see robot/start_node.sh). To run it by hand inside
the MentorPi container (zsh):
    ros2 launch ~/shared/Ackermann_pi/launch/my_bringup.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# The vendor workspace. The robot runs with need_compile=False, which means the
# vendor reads launch files from src/ rather than from install/; this file
# does the same so both start-ups use identical files.
SRC = '/home/ubuntu/ros2_ws/src'

# This repository, worked out from where this file is, so my own scripts are
# found in whichever folder the repository was cloned to.
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def vendor_launch(package, src_folder, file_name, arguments=None):
    """Include one of the vendor's launch files, the same way the vendor does."""
    if os.environ.get('need_compile', 'False') == 'True':
        folder = get_package_share_directory(package)
    else:
        folder = os.path.join(SRC, src_folder)
    path = os.path.join(folder, 'launch', file_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
    )


def generate_launch_description():
    # Chassis: motor board driver, odometry and the EKF that fuses the IMU.
    # Every program that drives the robot needs this.
    controller = vendor_launch('controller', 'driver/controller',
                               'controller.launch.py')

    # Sensors.
    lidar = vendor_launch('peripherals', 'peripherals', 'lidar.launch.py')
    depth_camera = vendor_launch('peripherals', 'peripherals',
                                 'depth_camera.launch.py')

    # One beep about 5 seconds after start: the "ready" signal.
    ready_beep = Node(
        package='bringup',
        executable='startup_check',
        output='screen',
    )

    # Repairs the lidar scans for the mapper. The LD19 sends 446 to 450 readings
    # per turn and slam_toolbox rejects any scan whose count differs from the
    # first, so scan_fix re-bins /scan_raw into 450 fixed slots and publishes
    # /scan. It is a plain script, not a package, so it is started by path.
    scan_fix = ExecuteProcess(
        cmd=['python3', os.path.join(REPO, 'scripts', 'scan_fix.py')],
        output='screen',
    )

    return LaunchDescription([
        ready_beep,
        controller,
        lidar,
        depth_camera,
        scan_fix,
    ])
