import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gz_share = get_package_share_directory('ros_gz_sim')
    desc_share = get_package_share_directory('robotfoot_description')
    sim_share = get_package_share_directory('robotfoot_simulation')

    world_path = os.path.join(sim_share, 'worlds', 'soccer_field.sdf')
    controllers_yaml = os.path.join(sim_share, 'config', 'robotfoot_controllers.yaml')
    urdf_path = os.path.join(desc_share, 'urdf', 'robotfoot.urdf')
    meshes_dir = os.path.join(desc_share, 'meshes')

    # Resolve controller YAML and absolute file:// mesh paths so Gazebo Harmonic
    # always finds every SolidWorks STL mesh cleanly.
    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = (
            f.read()
            .replace('__CONTROLLERS_YAML__', controllers_yaml)
            .replace('package://robotfoot_description/meshes/', f'file://{meshes_dir}/')
        )

    # Also export GZ_SIM_RESOURCE_PATH for package:// URI fallback
    share_parent = os.path.dirname(desc_share)
    existing_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    new_gz_path = f'{share_parent}:{existing_gz_path}' if existing_gz_path else share_parent

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=new_gz_path,
    )

    # Launch arguments
    camera_source_arg = DeclareLaunchArgument(
        'camera_source',
        default_value='usb',
        description='Camera input source: "usb" (physical USB webcam) or "sim" (Gazebo head camera).'
    )
    camera_index_arg = DeclareLaunchArgument(
        'camera_index',
        default_value='0',
        description='OpenCV VideoCapture index for USB camera (e.g., 0 for /dev/video0).'
    )
    ball_color_arg = DeclareLaunchArgument(
        'ball_color',
        default_value='orange',
        description='Target ball color preset: orange, red, yellow, green, blue, or white.'
    )
    show_window_arg = DeclareLaunchArgument(
        'show_window',
        default_value='true',
        description='Display live OpenCV ball detection window.'
    )

    camera_source = LaunchConfiguration('camera_source')
    camera_index = LaunchConfiguration('camera_index')
    ball_color = LaunchConfiguration('ball_color')
    show_window = LaunchConfiguration('show_window')

    image_topic = PythonExpression([
        "'/usb_camera/image_raw' if '", camera_source, "' == 'usb' else '/sim_camera/image_raw'"
    ])

    # 1. Start Gazebo Harmonic
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-v 4 -r {world_path}'}.items(),
    )

    # 2. Bridge Gazebo <-> ROS 2 topics (/clock, /cmd_vel, /sim_camera/image_raw)
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/sim_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        ],
        output='screen',
    )

    # 3. Publish RobotFoot TF & /robot_description
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # 4. Spawn SolidWorks RobotFoot in Gazebo facing the soccer ball and goal
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'robotfoot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.01',
        ],
        output='screen',
    )

    # 5. Spawn ros2_control controllers after Gazebo finishes loading the model
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    whole_body_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'whole_body_controller',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    # 6. USB Camera publisher (only active when camera_source:=usb)
    usb_camera_node = Node(
        package='robotfoot_vision',
        executable='usb_camera_node',
        name='usb_camera_node',
        condition=IfCondition(PythonExpression(["'", camera_source, "' == 'usb'"])),
        parameters=[{
            'camera_index': ParameterValue(camera_index, value_type=int),
            'frame_rate': 20.0,
            'width': 640,
            'height': 480,
        }],
        output='screen',
    )

    # 7. OpenCV Ball Detector (works with either USB cam or Gazebo head cam)
    ball_detector_node = Node(
        package='robotfoot_vision',
        executable='ball_detector_node',
        name='ball_detector_node',
        parameters=[{
            'image_topic': image_topic,
            'ball_color': ball_color,
            'show_window': ParameterValue(show_window, value_type=bool),
            'use_sim_time': False,
        }],
        output='screen',
    )

    # 8. Autonomous Soccer Controller (Search -> Run -> Shoot -> Victory!)
    soccer_behavior_node = Node(
        package='robotfoot_control',
        executable='soccer_behavior_node',
        name='soccer_behavior_node',
        parameters=[{
            'camera_source': camera_source,
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        set_gz_resource_path,
        camera_source_arg,
        camera_index_arg,
        ball_color_arg,
        show_window_arg,
        gazebo,
        ros_gz_bridge,
        robot_state_publisher,
        spawn_robot,
        TimerAction(
            period=4.5,
            actions=[
                joint_state_broadcaster,
                whole_body_controller,
            ],
        ),
        usb_camera_node,
        ball_detector_node,
        TimerAction(
            period=6.5,
            actions=[
                soccer_behavior_node,
            ],
        ),
    ])
