from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # use_sim_time diatur di dalam node. Parameter lain (default_timeout_sec)
    # dapat diubah lewat: ros2 launch ... --ros-args atau ros2 param set.
    return LaunchDescription([
        Node(
            package='robot_task_manager',
            executable='task_manager',
            name='task_manager',
            output='screen',
            parameters=[{'default_timeout_sec': 120.0}],
        ),
    ])
