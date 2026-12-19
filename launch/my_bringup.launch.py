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
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString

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


def vendor_folder(package, src_folder):
    """Where a vendor package's files are, the same way the vendor finds them."""
    if os.environ.get('need_compile', 'False') == 'True':
        return get_package_share_directory(package)
    return os.path.join(SRC, src_folder)


def chassis_with_bias_fix(lidar_odom):
    """The vendor's controller.launch.py, rebuilt with gyro_bias in the IMU chain.

    Same nodes and settings as the vendor's controller.launch.py and
    imu_filter.launch.py (read 2026-12-15), with two changes: the gyro goes
    through gyro_bias between imu_calib and the complementary filter, and the
    filter's own bias estimation is off (gyro_bias does that job).
        imu_raw -> imu_calib -> imu_corrected -> gyro_bias -> imu_unbiased
                -> complementary filter -> /imu -> EKF

    lidar_odom true (piece 7) adds lidar odometry: rf2o turns consecutive
    scans into a speed, odom_prep gives it and the commanded speed honest
    uncertainties, and the EKF fuses both speeds (plus the IMU's heading and
    turn rate). False keeps the vendor's EKF inputs.
        /scan -> rf2o -> /odom_rf2o -> odom_prep -> /odom_lidar -> EKF
        /odom_raw (commanded)       -> odom_prep -> /odom_cmd   -> EKF
    """
    controller_dir = vendor_folder('controller', 'driver/controller')
    calibration_dir = vendor_folder('calibration', 'calibration')

    # motor board driver, robot model (TF) and the vendor odometry
    odom_publisher = vendor_launch('controller', 'driver/controller', 'odom_publisher.launch.py',
                                   {'imu_frame': 'imu_link', 'frame_prefix': '',
                                    'base_frame': 'base_footprint', 'odom_frame': 'odom',
                                    'namespace': '', 'use_namespace': 'false'})
    imu_calib = Node(
        package='imu_calib', executable='apply_calib', name='imu_calib', output='screen',
        parameters=[{'calib_file': os.path.join(calibration_dir, 'config/imu_calib.yaml')}],
        remappings=[('raw', '/ros_robot_controller/imu_raw'), ('corrected', 'imu_corrected')])
    gyro_bias = Node(package='ackermann_pi', executable='gyro_bias.py', output='screen')
    imu_filter = Node(
        package='imu_complementary_filter', executable='complementary_filter_node',
        name='imu_filter', output='screen',
        # do_bias_estimation off: gyro_bias already removes the bias. With both
        # on (2026-12-19) gyro_bias's output averaged 0.00000 rad/s parked but
        # the filter's own stale estimate put +0.00027 rad/s back on /imu.
        parameters=[{'use_mag': False, 'do_bias_estimation': False,
                     'do_adaptive_gain': True, 'publish_debug_topics': True}],
        remappings=[('/tf', 'tf'), ('/imu/data_raw', 'imu_unbiased'), ('imu/data', 'imu')])
    def ekf(extra, condition):
        return Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            output='screen',
            parameters=[ReplaceString(source_file=os.path.join(controller_dir, 'config/ekf.yaml'),
                                      replacements={'namespace/': ''}),
                        {'use_sim_time': False}, extra],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('odometry/filtered', 'odom'),
                        ('cmd_vel', 'controller/cmd_vel')],
            condition=condition)
    # The vendor's ekf.yaml already lists odom1: odom_rf2o with x, y and yaw
    # positions, but nothing published it. Here the lidar gives speed only
    # (vx, vy): its heading would fight the IMU's, which is now the better one.
    ekf_lidar = ekf({'odom0': 'odom_cmd', 'odom1': 'odom_lidar',
                     'odom1_config': [False, False, False, False, False, False,
                                      True, True, False, False, False, False,
                                      False, False, False],
                     'odom1_relative': False, 'odom1_differential': False},
                    IfCondition(lidar_odom))
    ekf_vendor = ekf({}, UnlessCondition(lidar_odom))
    rf2o = Node(
        package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry', output='log',     # it logs every scan
        parameters=[{'laser_scan_topic': '/scan', 'odom_topic': '/odom_rf2o',
                     'publish_tf': False,              # the EKF owns odom -> base_footprint
                     'base_frame_id': 'base_footprint', 'odom_frame_id': 'odom',
                     'init_pose_from_topic': '', 'freq': 10.0}],   # lidar is 10 Hz
        condition=IfCondition(lidar_odom))
    odom_prep = Node(package='ackermann_pi', executable='odom_prep.py', output='screen',
                     condition=IfCondition(lidar_odom))
    # the vendor starts the IMU chain 5 s late (after the board driver is up)
    return [odom_publisher, TimerAction(period=5.0, actions=[imu_calib, gyro_bias, imu_filter]),
            ekf_lidar, ekf_vendor, rf2o, odom_prep]


def generate_launch_description():
    # Chassis: motor board driver, odometry, IMU chain and the EKF that fuses
    # the IMU. Every program that drives the robot needs this.
    # imu_bias_fix:=true (default) uses chassis_with_bias_fix(); false starts
    # the vendor's controller.launch.py unchanged, for comparison.
    bias_fix = LaunchConfiguration('imu_bias_fix')
    controller = GroupAction(
        [vendor_launch('controller', 'driver/controller', 'controller.launch.py')],
        condition=UnlessCondition(bias_fix))
    controller_fixed = GroupAction(chassis_with_bias_fix(LaunchConfiguration('lidar_odom')),
                                   condition=IfCondition(bias_fix))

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
        DeclareLaunchArgument('imu_bias_fix', default_value='true',
                              description='true: gyro_bias in the IMU chain; false: vendor chain'),
        DeclareLaunchArgument('lidar_odom', default_value='true',
                              description='true: EKF also fuses rf2o lidar speed (needs imu_bias_fix)'),
        ready_beep,
        controller,
        controller_fixed,
        lidar,
        depth_camera,
        scan_fix,
        drive_controller,
        depth_scan,
    ])
