import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('ugv_bringup')

    # 1. Bring up all hardware drivers, sensors, URDF, and safety filter
    hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_share, 'launch', 'hardware.launch.py')
        ])
    )

    # 2. Start robot_localization EKF (sensor fusion odom + imu)
    #    Only useful when IMU/encoders are running (use_ekf:=true use_imu:=true ...).
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_share, 'launch', 'ekf.launch.py')
        ]),
        condition=IfCondition(LaunchConfiguration('use_ekf'))
    )

    # 3. Path to RViz2 configuration
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'testing_some.rviz')

    # 4. Start RViz2 with correct display layout
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': False}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_ekf', default_value='false'),
        hardware_launch,
        ekf_launch,
        rviz_node
    ])
