"""
Nav2 (NOT part of the Pixhawk command flow; kept for later map-based navigation).

Requires odom -> base_footprint (EKF with IMU/encoders) and map -> odom (SLAM).
Nav2 velocity output is remapped to /nav/cmd_vel so it never drives
the motors directly; route it through the safety filter if you use it.
Note: the Jazzy navigation_launch.py also starts collision_monitor and
docking_server, which need their own parameters before this will fully start.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap


def generate_launch_description():
    pkg_share = get_package_share_directory('ugv_bringup')
    nav2_params_path = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    return LaunchDescription([
        GroupAction(actions=[
            SetRemap(src='cmd_vel', dst='nav/cmd_vel'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')]),
                launch_arguments={'params_file': nav2_params_path, 'use_sim_time': 'false',
                                  'autostart': 'true'}.items()),
        ])
    ])
