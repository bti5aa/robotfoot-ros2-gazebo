from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    transport_arg = DeclareLaunchArgument(
        'transport',
        default_value='serial',
        description='Link to ESP32: "serial" (USB) or "udp" (Wi-Fi).'
    )
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial device for ESP32 when transport:=serial.'
    )
    esp32_ip_arg = DeclareLaunchArgument(
        'esp32_ip',
        default_value='192.168.1.50',
        description='ESP32 IP address when transport:=udp.'
    )
    udp_port_arg = DeclareLaunchArgument(
        'udp_port',
        default_value='8888',
        description='ESP32 UDP listen port when transport:=udp.'
    )
    camera_index_arg = DeclareLaunchArgument(
        'camera_index',
        default_value='0',
        description='USB webcam index for OpenCV VideoCapture.'
    )
    ball_color_arg = DeclareLaunchArgument(
        'ball_color',
        default_value='orange',
        description='Ball color preset: orange, red, yellow, green, blue, or white.'
    )
    show_window_arg = DeclareLaunchArgument(
        'show_window',
        default_value='true',
        description='Show interactive OpenCV ball detector window.'
    )

    usb_camera_node = Node(
        package='robotfoot_vision',
        executable='usb_camera_node',
        name='usb_camera_node',
        parameters=[{
            'camera_index': ParameterValue(LaunchConfiguration('camera_index'), value_type=int),
            'frame_rate': 20.0,
            'width': 640,
            'height': 480,
        }],
        output='screen',
    )

    ball_detector_node = Node(
        package='robotfoot_vision',
        executable='ball_detector_node',
        name='ball_detector_node',
        parameters=[{
            'image_topic': '/usb_camera/image_raw',
            'ball_color': LaunchConfiguration('ball_color'),
            'show_window': ParameterValue(LaunchConfiguration('show_window'), value_type=bool),
        }],
        output='screen',
    )

    soccer_behavior_node = Node(
        package='robotfoot_control',
        executable='soccer_behavior_node',
        name='soccer_behavior_node',
        parameters=[{
            'camera_source': 'usb',
            'use_sim_time': False,
        }],
        output='screen',
    )

    esp32_bridge_node = Node(
        package='robotfoot_hardware',
        executable='esp32_bridge_node',
        name='esp32_bridge_node',
        parameters=[{
            'transport': LaunchConfiguration('transport'),
            'serial_port': LaunchConfiguration('serial_port'),
            'esp32_ip': LaunchConfiguration('esp32_ip'),
            'udp_port': ParameterValue(LaunchConfiguration('udp_port'), value_type=int),
            'stream_hz': 50.0,
        }],
        output='screen',
    )

    return LaunchDescription([
        transport_arg,
        serial_port_arg,
        esp32_ip_arg,
        udp_port_arg,
        camera_index_arg,
        ball_color_arg,
        show_window_arg,
        usb_camera_node,
        ball_detector_node,
        soccer_behavior_node,
        esp32_bridge_node,
    ])
