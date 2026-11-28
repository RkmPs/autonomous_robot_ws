import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_dir = get_package_share_directory('robot_bringup')
    slam_dir = get_package_share_directory('slam_toolbox')

    slam_params = os.path.join(
        bringup_dir,
        'config',
        'slam_params.yaml'
    )

    slam_launch = os.path.join(
        slam_dir,
        'launch',
        'online_async_launch.py'
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'slam_params_file': slam_params,
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_lifecycle_manager': 'false',
            }.items()
        )
    ])
