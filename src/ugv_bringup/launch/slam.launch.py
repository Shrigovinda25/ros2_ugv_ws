import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('ugv_bringup')
    
    # Path to SLAM Toolbox configuration
    slam_config_path = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')

    return LaunchDescription([
        # Run SLAM Toolbox asynchronous mapping node
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config_path, {'use_sim_time': False}]
        )
    ])
