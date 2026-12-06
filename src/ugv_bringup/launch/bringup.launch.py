"""
Full bringup: hardware + command pipeline, plus EKF / SLAM only when they can work.

  ros2 launch ugv_bringup bringup.launch.py                         # Pixhawk mode
  ros2 launch ugv_bringup bringup.launch.py initial_mode:=dummy     # dummy Pixhawk
  ros2 launch ugv_bringup bringup.launch.py use_imu:=true use_encoders:=true use_slam:=true

The EKF needs at least one motion input (IMU and/or encoders) to publish
odom -> base_footprint, and SLAM needs that transform. Both are off by default.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    pkg_share = get_package_share_directory('ugv_bringup')
    lc = LaunchConfiguration

    passthrough = ['pixhawk_connection', 'pixhawk_baud', 'pixhawk_source',
                   'initial_mode', 'avoid_mode', 'use_imu', 'use_encoders']
    defaults = {'pixhawk_connection': '/dev/ttyACM0', 'pixhawk_baud': '115200',
                'pixhawk_source': 'mavlink', 'initial_mode': 'pixhawk', 'avoid_mode': 'steer',
                'use_imu': 'false', 'use_encoders': 'false'}
    args = [DeclareLaunchArgument(n, default_value=defaults[n]) for n in passthrough]
    args.append(DeclareLaunchArgument('use_slam', default_value='false'))

    hw_args = {n: lc(n) for n in passthrough}
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'hardware.launch.py')),
        launch_arguments=hw_args.items())

    have_odom = PythonExpression(["'", lc('use_imu'), "' == 'true' or '", lc('use_encoders'), "' == 'true'"])
    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'ekf.launch.py')),
        condition=IfCondition(have_odom))

    slam_ok = PythonExpression(["'", lc('use_slam'), "' == 'true' and (", have_odom, ")"])
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'slam.launch.py')),
        condition=IfCondition(slam_ok))

    return LaunchDescription(args + [hardware, ekf, slam])
