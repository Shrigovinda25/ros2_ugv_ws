"""
Hardware + command pipeline for the UGV.

Motion path (exactly one /cmd_vel publisher):
  Pixhawk (MAVLink) or dummy values
      -> pixhawk_bridge  -> /pixhawk/cmd_vel
      -> safety_filter   -> /cmd_vel         (stops/steers around obstacles, needs ARM from dashboard)
      -> ztr_motor_driver

Launch arguments:
  lidar_port            serial device of the RPLidar (default: /dev/rplidar if the udev rule
                        is installed, else the CP210x by-id link, else /dev/ttyUSB0)
  pixhawk_connection    pymavlink connection string, e.g. /dev/ttyACM0 or udpin:0.0.0.0:14550
  pixhawk_baud          serial baud for the Pixhawk link
  pixhawk_source        'mavlink' (direct) or 'ros' (subscribe to a Twist, e.g. from MAVROS)
  initial_mode          'pixhawk' or 'dummy' (can be changed from the dashboard)
  avoid_mode            'steer' (turn away from obstacles) or 'stop' (only stop)
  use_imu, use_encoders start mpu6050_node / encoder_odom (both off until the hardware works)
"""

import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_lidar_port():
    # Stable names first; never guess "the second USB serial device".
    if os.path.exists('/dev/rplidar'):
        return '/dev/rplidar'
    by_id = sorted(glob.glob('/dev/serial/by-id/*CP210*')) + sorted(glob.glob('/dev/serial/by-id/*Silicon_Labs*'))
    if by_id:
        return by_id[0]
    return '/dev/ttyUSB0'


def generate_launch_description():
    pkg_share = get_package_share_directory('ugv_bringup')
    with open(os.path.join(pkg_share, 'urdf', 'ugv.urdf'), 'r') as infp:
        robot_desc = infp.read()

    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('lidar_port', default_value=_default_lidar_port(),
                              description='Serial port for RPLidar A1 (install udev/99-ugv.rules for /dev/rplidar)'),
        DeclareLaunchArgument('lidar_baud', default_value='115200'),
        DeclareLaunchArgument('pixhawk_connection', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('pixhawk_baud', default_value='115200'),
        DeclareLaunchArgument('pixhawk_source', default_value='mavlink'),
        DeclareLaunchArgument('initial_mode', default_value='pixhawk'),
        DeclareLaunchArgument('avoid_mode', default_value='steer'),
        DeclareLaunchArgument('use_imu', default_value='false'),
        DeclareLaunchArgument('use_encoders', default_value='false'),
    ]

    nodes = [
        # 1. Static TF tree from the URDF
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': False}]),

        # 2. RPLidar A1
        Node(package='rplidar_ros', executable='rplidar_composition', name='rplidar_composition',
             output='screen',
             parameters=[{'serial_port': lc('lidar_port'), 'serial_baudrate': lc('lidar_baud'),
                          'frame_id': 'laser', 'inverted': False, 'angle_compensate': True}]),

        # 3. MPU6050 IMU (off by default: currently fails with I2C errno 121, check wiring)
        Node(package='ugv_bringup', executable='mpu6050_node', name='mpu6050_node', output='screen',
             condition=IfCondition(lc('use_imu')),
             parameters=[{'i2c_bus': 1, 'i2c_address': 0x68, 'frame_id': 'imu_link', 'update_rate': 50.0}]),

        # 4. Wheel encoders (off by default: encoder wiring removed)
        Node(package='ugv_bringup', executable='encoder_odom', name='encoder_odom', output='screen',
             condition=IfCondition(lc('use_encoders')),
             parameters=[{'wheel_radius': 0.035, 'wheel_base': 0.20, 'ppr': 600.0, 'edges_per_pulse': 2,
                          'left_a_pin': 17, 'left_b_pin': 27, 'right_a_pin': 23, 'right_b_pin': 24,
                          'publish_tf': False, 'odom_frame': 'odom', 'base_frame': 'base_footprint',
                          'update_rate': 50.0}]),

        # 5. Motor driver. Pin numbers are NOT overridden here: the node defaults
        #    (left 16/20, right 5/6) are the verified wiring.
        Node(package='ugv_bringup', executable='ztr_motor_driver', name='ztr_motor_driver', output='screen',
             parameters=[{'wheel_base': 0.36, 'max_linear_speed': 0.35, 'max_angular_speed': 1.5,
                          'min_pwm': 15.0, 'max_pwm': 80.0, 'cmd_vel_timeout': 0.5, 'pwm_frequency': 1000}]),

        # 6. Pixhawk bridge: real Pixhawk or dummy Pixhawk -> /pixhawk/cmd_vel
        Node(package='ugv_bringup', executable='pixhawk_bridge', name='pixhawk_bridge', output='screen',
             parameters=[{'initial_mode': lc('initial_mode'), 'source': lc('pixhawk_source'),
                          'mavlink_connection': lc('pixhawk_connection'), 'mavlink_baud': lc('pixhawk_baud'),
                          'max_linear': 0.35, 'max_angular': 1.5}]),

        # 7. Safety filter: the only /cmd_vel publisher
        Node(package='ugv_bringup', executable='safety_filter', name='safety_filter', output='screen',
             parameters=[{'avoid_mode': lc('avoid_mode'), 'max_linear': 0.35, 'max_angular': 1.5}]),

        # 8. Web dashboard (camera, YOLO, mode switch, arm). Publishes no motion commands.
        Node(package='ugv_bringup', executable='web_server', name='ugv_web_server_node', output='screen',
             parameters=[{'initial_mode': lc('initial_mode')}]),

        # 9. L76X GPS
        Node(package='ugv_bringup', executable='gps_node', name='gps_node', output='screen',
             parameters=[{'serial_port': '/dev/ttyAMA0', 'baudrate': 9600, 'publish_rate': 5.0,
                          'frame_id': 'gps_link'}]),
    ]
    return LaunchDescription(args + nodes)
