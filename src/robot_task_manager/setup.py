from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_task_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='recane',
    maintainer_email='recane@todo.todo',
    description='Task manager for the autonomous transporter robot',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'task_manager = robot_task_manager.task_manager_node:main',
            'task_client = robot_task_manager.task_client:main',
            'wait_for_map_odom = robot_task_manager.wait_for_map_odom:main',
            'station_record = robot_task_manager.station_record:main',
            'delivery_manager = robot_task_manager.delivery_manager_node:main',
            'transporter_app = robot_task_manager.app_cli:main',
            'wait_for_sim = robot_task_manager.wait_for_sim:main',
            'auto_initial_pose = robot_task_manager.auto_initial_pose:main',
        ],
    },
)
