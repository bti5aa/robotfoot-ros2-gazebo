from setuptools import find_packages, setup

package_name = 'robotfoot_vision'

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
    description='OpenCV USB camera publisher and ball detector for RobotFoot.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'usb_camera_node = robotfoot_vision.usb_camera_node:main',
            'ball_detector_node = robotfoot_vision.ball_detector_node:main',
        ],
    },
)
