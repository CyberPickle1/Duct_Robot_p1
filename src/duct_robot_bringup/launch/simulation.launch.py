"""Gazebo with the duct network, the robot, localization, navigation and RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = Path(get_package_share_directory('duct_robot_bringup'))
    description = Path(get_package_share_directory('duct_robot_description'))
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='open RViz'),
        DeclareLaunchArgument('navigate', default_value='true', description='start the mission'),
        DeclareLaunchArgument('x', default_value='7.8', description='start of the route, m'),
        DeclareLaunchArgument('y', default_value='-1.03', description='start of the route, m'),
        DeclareLaunchArgument('use_walls', default_value='true',
                              description='correct the position with the depth camera'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch' / 'gazebo.launch.py')),
            launch_arguments={
                'world': str(description / 'worlds' / 'duct.world'),
                'gui': LaunchConfiguration('gui'),
            }.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[sim_time, {'robot_description': ParameterValue(
                Command(['xacro ', str(description / 'urdf' / 'robot.urdf.xacro')]),
                value_type=str)}],
        ),
        # Puts the front centre of the robot on the first cell of the route,
        # just above the duct floor (z = 2.75 m).
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-topic', 'robot_description', '-entity', 'duct_robot',
                       '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '2.83', '-timeout', '120'],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch' / 'localization.launch.py')),
            launch_arguments={
                'use_walls': LaunchConfiguration('use_walls'),
                'start': ['[', LaunchConfiguration('x'), ', ', LaunchConfiguration('y'), ', 2.817]'],
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch' / 'navigation.launch.py')),
            condition=IfCondition(LaunchConfiguration('navigate')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(description / 'rviz' / 'duct_robot.rviz')],
            parameters=[sim_time],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
