from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile


def generate_launch_description():
    bringup_dir = Path(get_package_share_directory('robot_bringup'))
    params_file = ParameterFile(
        str(bringup_dir / 'config' / 'nav2_params.yaml'),
        allow_substs=True,
    )

    # Rantai cmd_vel (sama dengan nav2_bringup Lyrical):
    # controller_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
    # -> collision_monitor -> /omni_base_controller/cmd_vel (diatur di params)
    cmd_vel_remap = [('cmd_vel', 'cmd_vel_nav')]

    def nav2_node(package, executable, name, remappings=None):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            parameters=[params_file],
            remappings=remappings or [],
        )

    nodes = [
        nav2_node('nav2_controller', 'controller_server',
                  'controller_server', cmd_vel_remap),
        nav2_node('nav2_planner', 'planner_server', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server',
                  'behavior_server', cmd_vel_remap),
        nav2_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav2_node('nav2_waypoint_follower', 'waypoint_follower',
                  'waypoint_follower'),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother',
                  'velocity_smoother', cmd_vel_remap),
        nav2_node('nav2_collision_monitor', 'collision_monitor',
                  'collision_monitor'),
    ]

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': [
                'controller_server',
                'planner_server',
                'behavior_server',
                'velocity_smoother',
                'collision_monitor',
                'bt_navigator',
                'waypoint_follower',
            ],
        }],
    )

    return LaunchDescription([
        SetParameter('use_sim_time', True),
        *nodes,
        lifecycle_manager,
    ])
