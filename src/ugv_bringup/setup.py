import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ugv_bringup'


def tree(src, dst_root):
    """Install every file under src/ keeping sub-directories (glob('www/*') can't do that)."""
    out = []
    for dirpath, _, files in os.walk(src):
        if files:
            rel = os.path.relpath(dirpath, src)
            dst = os.path.join(dst_root, rel) if rel != '.' else dst_root
            out.append((dst, [os.path.join(dirpath, f) for f in files]))
    return out


share = os.path.join('share', package_name)

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (os.path.join(share, 'launch'), glob('launch/*.launch.py')),
        (os.path.join(share, 'config'), glob('config/*.yaml')),
        (os.path.join(share, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join(share, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join(share, 'udev'), glob('udev/*.rules')),
        (os.path.join(share, 'models'), glob('ugv_bringup/*.pt')),
    ] + tree('www', os.path.join(share, 'www')),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='carrugv',
    maintainer_email='ssn7406n@gmail.com',
    description='ROS 2 Jazzy bringup for the outdoor SAR UGV: Pixhawk command bridge, '
                'safety filter, motor driver, sensors and web dashboard',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pixhawk_bridge = ugv_bringup.pixhawk_bridge:main',
            'safety_filter = ugv_bringup.safety_filter:main',
            'ztr_motor_driver = ugv_bringup.ztr_motor_driver:main',
            'web_server = ugv_bringup.web_server:main',
            'gps_node = ugv_bringup.gps_node:main',
            'mpu6050_node = ugv_bringup.mpu6050_node:main',
            'encoder_odom = ugv_bringup.encoder_odom:main',
            'ugv_dashboard = ugv_bringup.ugv_dashboard:main',
            'realsense_preview = ugv_bringup.realsense_preview:main',
            'yolo_realsense_detect = ugv_bringup.yolo_realsense_detect:main',
        ],
    },
)
