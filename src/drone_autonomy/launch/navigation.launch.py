"""Go-to-goal navigation with obstacle avoidance on the obstacle course.

ros2 launch drone_autonomy navigation.launch.py
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{pose: {position: {x: 20.0}}}"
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
    config = os.path.join(share, 'config', 'navigation.yaml')
    sim_launch = os.path.join(
        get_package_share_directory('drone_gazebo'), 'launch', 'sim.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz window'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={
                'world': 'obstacle_course',
                'gui': LaunchConfiguration('gui'),
                'down_camera': 'false',
            }.items(),
        ),
        Node(package='drone_autonomy', executable='flight_controller',
             parameters=[config], output='screen'),
        Node(package='drone_autonomy', executable='go_to_goal',
             parameters=[config], output='screen'),
        Node(package='drone_autonomy', executable='path_driver', namespace='pillar',
             parameters=[config], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'navigation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
