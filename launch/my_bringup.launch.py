"""My own start-up for the MentorPi A1.

Starts only what my programs need: the chassis driver, the two sensors,
scan_fix, drive_controller (the gate every drive command passes through) and
depth_scan (depth camera obstacles as a scan). It leaves out the vendor's
gamepad nodes (joystick_control used a whole CPU core even with no button
pressed), the phone-app nodes (line following, object tracking, hand gesture,
lidar app), init_pose (seen not to finish on this robot; my programs centre
the steering with their first moving command) and the two bridges for the
laptop browser viewer, which now have their own launch file,
launch/viewer.launch.py, to start only when needed.

It reuses the vendor's own launch files by path and does not change them, so
the vendor start-up still works as before.

It is part of this repository's ROS 2 package, ackermann_pi, built in the
clone in the folder the Pi and the container share; the robot's boot runs it
from there (see robot/start_node.sh). To run it by hand inside the MentorPi
container (zsh), after building the package (see CMakeLists.txt):
    source ~/shared/Ackermann_pi/install/setup.zsh
    ros2 launch ackermann_pi my_bringup.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# The vendor workspace. The robot runs with need_compile=False, which means the
# vendor reads launch files from src/ rather than from install/; this file
# does the same so both start-ups use identical files.
SRC = '/home/ubuntu/ros2_ws/src'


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
    # /scan. It is installed by this package (see CMakeLists.txt).
    scan_fix = Node(
        package='ackermann_pi',
        executable='scan_fix.py',
        output='screen',
    )

    # The one gate for drive commands: e-stop, watchdog, lidar collision
    # guard, PID heading hold and steering trim (piece 3). Keyboard, GUI and
    # (later) Nav2 send to it; it alone sends /controller/cmd_vel.
    drive_settings = os.path.join(get_package_share_directory('ackermann_pi'),
                                  'config', 'drive.yaml')
    drive_controller = Node(
        package='ackermann_pi',
        executable='drive_controller.py',
        parameters=[drive_settings],
        output='screen',
    )

    # Depth camera obstacles flattened into a scan, /depth_scan (piece 5):
    # things lower or higher than the lidar's slice that the robot would hit.
    depth_scan = Node(
        package='ackermann_pi',
        executable='depth_scan.py',
        output='screen',
    )

    return LaunchDescription([
        ready_beep,
        controller,
        lidar,
        depth_camera,
        scan_fix,
        drive_controller,
        depth_scan,
    ])
