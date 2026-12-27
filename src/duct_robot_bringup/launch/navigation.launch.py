from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('duct_robot_bringup'))
    use_sim_time = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'cleanduct3.npz')),
        DeclareLaunchArgument('route', default_value=str(share / 'maps' / 'cleanduct3_route.npz')),
        Node(
            package='duct_robot',
            executable='odom_tf_broadcaster',
            parameters=[use_sim_time],
        ),
        Node(
            package='duct_robot',
            executable='navigator',
            output='screen',
            parameters=[
                str(share / 'config' / 'navigator.yaml'),
                use_sim_time,
                {'map_file': LaunchConfiguration('map'),
                 'route_file': LaunchConfiguration('route')},
            ],
        ),
    ])
