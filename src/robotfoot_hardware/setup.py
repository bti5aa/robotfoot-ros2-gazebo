import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robotfoot_hardware'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RobotFoot Team',
    maintainer_email='user@example.com',
    description='ROS 2 to ESP32 real-hardware bridge for RobotFoot.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'esp32_bridge_node = robotfoot_hardware.esp32_bridge_node:main',
        ],
    },
)
