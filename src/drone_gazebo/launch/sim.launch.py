"""Start Gazebo with one of the project worlds and spawn the Hector drone in it.

ros2 launch drone_gazebo sim.launch.py world:=obstacle_course gui:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = get_package_share_directory('drone_description')
    gazebo_share = get_package_share_directory('drone_gazebo')
    gazebo_ros_launch = os.path.join(get_package_share_directory('gazebo_ros'), 'launch')

    arguments = [
        DeclareLaunchArgument('world', default_value='empty',
                              description='empty, obstacle_course or vehicle_tracking'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false runs Gazebo without its window'),
        DeclareLaunchArgument('x', default_value='0.0', description='spawn position'),
        DeclareLaunchArgument('y', default_value='0.0', description='spawn position'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='spawn heading [rad]'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('front_camera', default_value='true'),
        DeclareLaunchArgument('down_camera', default_value='true'),
    ]

    environment = [
        # Lets Gazebo find the drone mesh (package://drone_description/...) and our models.
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.dirname(description_share)),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(gazebo_share, 'models')),
        # All models are local. Without this Gazebo waits for the online model database.
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
    ]

    if os.path.isdir('/usr/share/gazebo-11'):
        # Normally set by /usr/share/gazebo/setup.bash; gzclient can crash without it.
        environment.append(
            AppendEnvironmentVariable('GAZEBO_RESOURCE_PATH', '/usr/share/gazebo-11'))

    server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_launch, 'gzserver.launch.py')),
        launch_arguments={
            'world': PathJoinSubstitution(
                [gazebo_share, 'worlds', [LaunchConfiguration('world'), '.world']]),
        }.items(),
    )
    client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_launch, 'gzclient.launch.py')),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', os.path.join(description_share, 'urdf', 'drone.urdf.xacro'),
            ' lidar:=', LaunchConfiguration('lidar'),
            ' front_camera:=', LaunchConfiguration('front_camera'),
            ' down_camera:=', LaunchConfiguration('down_camera'),
        ]),
        value_type=str,
    )
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )
    spawn_drone = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description', '-entity', 'drone', '-timeout', '120',
            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.2',
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    return LaunchDescription(
        arguments + environment + [server, client, state_publisher, spawn_drone])
