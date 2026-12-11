from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def num(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument('pickup_dwell_sec', default_value='3.0',
                              description='Jeda di pickup (detik)'),
        DeclareLaunchArgument('default_leg_timeout_sec', default_value='240.0',
                              description='Batas waktu per perjalanan, jam dinding'),
        DeclareLaunchArgument('default_timeout_sec', default_value='120.0',
                              description='Batas waktu default task_manager'),
        Node(
            package='robot_task_manager', executable='task_manager',
            name='task_manager', output='screen',
            parameters=[{'default_timeout_sec': num('default_timeout_sec')}],
        ),
        Node(
            package='robot_task_manager', executable='delivery_manager',
            name='delivery_manager', output='screen',
            parameters=[{
                'pickup_dwell_sec': num('pickup_dwell_sec'),
                'default_leg_timeout_sec': num('default_leg_timeout_sec'),
            }],
        ),
    ])
