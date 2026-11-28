import os

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Package directories
    gazebo_share = get_package_share_directory('robot_gazebo')
    description_share = get_package_share_directory('robot_description')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    # File paths
    world_file = os.path.join(
        gazebo_share, 'worlds', 'indoor_world.sdf'
    )

    robot_xacro = os.path.join(
        description_share, 'urdf', 'robot.urdf.xacro'
    )

    gazebo_launch = os.path.join(
        ros_gz_share, 'launch', 'gz_sim.launch.py'
    )

    # Start Gazebo with indoor world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        launch_arguments={
            'gz_args': ['-r ', world_file]
        }.items()
    )

    # Bridge simulation clock from Gazebo to ROS 2
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    # Bridge Gazebo GPU LiDAR scan to ROS 2 LaserScan
    lidar_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    # Generate robot description from Xacro
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            robot_xacro
        ]),
        value_type=str
    )

    # Publish robot description and TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    # Spawn robot into Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'indoor_world',
            '-topic', 'robot_description',
            '-name', 'autonomous_transporter',
            '-x', '0',
            '-y', '0',
            '-z', '0.02'
        ],
        output='screen'
    )

    # Spawn joint state broadcaster
    spawn_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60'
        ],
        output='screen'
    )

    # Spawn omni wheel controller
    spawn_omni_base_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'omni_base_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
            '--param-file',
            os.path.join(description_share, 'config', 'controllers.yaml')
        ],
        output='screen'
    )

    # Start joint state broadcaster after robot is spawned
    start_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[spawn_joint_state_broadcaster]
        )
    )

    # Start omni controller after joint state broadcaster
    start_omni_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_joint_state_broadcaster,
            on_exit=[spawn_omni_base_controller]
        )
    )

    return LaunchDescription([
        gazebo,
        clock_bridge,
        lidar_bridge,
        robot_state_publisher,
        start_joint_state_broadcaster,
        start_omni_controller,
        TimerAction(
            period=3.0,
            actions=[spawn_robot]
        )
    ])
