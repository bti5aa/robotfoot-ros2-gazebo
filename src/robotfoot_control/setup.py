from setuptools import find_packages, setup

package_name = 'robotfoot_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RobotFoot Team',
    maintainer_email='user@example.com',
    description='Autonomous soccer behavior controller for RobotFoot.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'soccer_behavior_node = robotfoot_control.soccer_behavior_node:main',
        ],
    },
)
