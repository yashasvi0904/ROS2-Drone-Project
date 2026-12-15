"""Detect the red car with the downward camera and follow it.

ros2 launch drone_autonomy tracking.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drone_autonomy')
    config = os.path.join(share, 'config', 'tracking.yaml')
    sim_launch = os.path.join(
        get_package_share_directory('drone_gazebo'), 'launch', 'sim.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz window'),
        DeclareLaunchArgument('x', default_value='4.0', description='start position'),
        DeclareLaunchArgument('y', default_value='-11.0', description='start position'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={
                'world': 'vehicle_tracking',
                'gui': LaunchConfiguration('gui'),
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'lidar': 'false',
                'front_camera': 'false',
            }.items(),
        ),
        Node(package='drone_autonomy', executable='flight_controller',
             parameters=[config], output='screen'),
        Node(package='drone_autonomy', executable='vehicle_detector',
             parameters=[config], output='screen'),
        Node(package='drone_autonomy', executable='vehicle_follower',
             parameters=[config], output='screen'),
        Node(package='drone_autonomy', executable='path_driver', namespace='vehicle',
             parameters=[config], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'tracking.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
