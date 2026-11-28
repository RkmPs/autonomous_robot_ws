from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    bringup_dir = Path(get_package_share_directory('robot_bringup'))
    nav2_dir = Path(get_package_share_directory('nav2_bringup'))

    map_file = bringup_dir / 'maps' / 'indoor_map.yaml'
    params_file = bringup_dir / 'config' / 'amcl_params.yaml'

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav2_dir / 'launch' / 'localization_launch.py')
        ),
        launch_arguments={
            'map': str(map_file),
            'params_file': str(params_file),
            'use_sim_time': 'True',
        }.items(),
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    return LaunchDescription([
        localization,
        lifecycle_manager,
    ])
