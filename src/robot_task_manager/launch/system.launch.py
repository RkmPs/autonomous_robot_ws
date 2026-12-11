from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def include(pkg, name, args=None):
        path = Path(get_package_share_directory(pkg)) / 'launch' / name
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments=(args or {}).items())

    def num(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    simulation = include('robot_gazebo', 'simulation.launch.py')

    wait_sim = Node(
        package='robot_task_manager', executable='wait_for_sim',
        name='wait_for_sim', output='screen',
        parameters=[{'timeout_sec': num('sim_timeout')}],
    )

    initial_pose = Node(
        package='robot_task_manager', executable='auto_initial_pose',
        name='auto_initial_pose', output='screen',
        condition=IfCondition(LaunchConfiguration('initial_pose')),
        parameters=[{
            'x': num('initial_x'), 'y': num('initial_y'),
            'yaw': num('initial_yaw'), 'timeout_sec': num('wait_timeout'),
        }],
    )

    def on_sim_ready(event, _context):
        if event.returncode == 0:
            return [
                LogInfo(msg='simulasi siap: menyalakan lokalisasi, initial pose, '
                            'Nav2 (lewat penjaga), dan manager'),
                include('robot_bringup', 'localization.launch.py'),
                initial_pose,
                include('robot_task_manager', 'bringup_navigation.launch.py',
                        {'wait_timeout': LaunchConfiguration('wait_timeout')}),
                include('robot_task_manager', 'autonomy.launch.py', {
                    'pickup_dwell_sec': LaunchConfiguration('pickup_dwell_sec'),
                    'default_leg_timeout_sec':
                        LaunchConfiguration('default_leg_timeout_sec'),
                    'default_timeout_sec': LaunchConfiguration('default_timeout_sec'),
                }),
            ]
        return [
            LogInfo(msg=f'simulasi tidak siap (kode {event.returncode}): '
                        'sistem dihentikan'),
            Shutdown(reason='simulasi tidak siap'),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('initial_pose', default_value='true',
                              description='Kirim initial pose otomatis (robot baru di-spawn)'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0',
                              description='radian'),
        DeclareLaunchArgument('sim_timeout', default_value='180.0',
                              description='Batas menunggu simulasi siap (detik)'),
        DeclareLaunchArgument('wait_timeout', default_value='120.0',
                              description='Batas menunggu map->odom (detik)'),
        DeclareLaunchArgument('pickup_dwell_sec', default_value='3.0'),
        DeclareLaunchArgument('default_leg_timeout_sec', default_value='240.0'),
        DeclareLaunchArgument('default_timeout_sec', default_value='120.0'),
        simulation,
        wait_sim,
        RegisterEventHandler(OnProcessExit(target_action=wait_sim, on_exit=on_sim_ready)),
    ])
