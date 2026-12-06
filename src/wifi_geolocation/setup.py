from setuptools import setup

package_name = 'wifi_geolocation'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='carrugv',
    maintainer_email='ssn7406n@gmail.com',
    description='Rough Wi-Fi based geolocation published as NavSatFix (display only)',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "wifi_geolocation_node = wifi_geolocation.wifi_geolocation:main",
        ],
    },
)
