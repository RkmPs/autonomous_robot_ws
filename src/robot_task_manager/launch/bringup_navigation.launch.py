from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_launch = (Path(get_package_share_directory('robot_bringup'))
                  / 'launch' / 'navigation.launch.py')

    waiter = Node(
        package='robot_task_manager',
        executable='wait_for_map_odom',
        name='wait_for_map_odom',
        output='screen',
        parameters=[{
            'timeout_sec': ParameterValue(
                LaunchConfiguration('wait_timeout'), value_type=float),
            'max_age_sec': 2.0,
        }],
    )

    def on_exit(event, _context):
        if event.returncode == 0:
            return [
                LogInfo(msg='map->odom tersedia: meluncurkan Nav2'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(nav_launch))),
            ]
        return [
            LogInfo(msg=f'map->odom tidak tersedia (kode {event.returncode}): '
                        'Nav2 TIDAK diluncurkan'),
            Shutdown(reason='map->odom tidak tersedia'),
        ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'wait_timeout', default_value='60.0',
            description='Batas menunggu map->odom (detik)'),
        waiter,
        RegisterEventHandler(OnProcessExit(target_action=waiter, on_exit=on_exit)),
    ])
