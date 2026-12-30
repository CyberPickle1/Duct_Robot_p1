"""Wheel odometry and the filter that fuses it with the IMU and the depth camera."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('duct_robot_bringup'))
    config = str(share / 'config' / 'localization.yaml')

    def value(name, kind):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    sim_time = {'use_sim_time': value('use_sim_time', bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('walls', default_value=str(share / 'maps' / 'cleanduct3_walls.npz')),
        DeclareLaunchArgument('use_walls', default_value='true',
                              description='correct the position with the depth camera'),
        DeclareLaunchArgument('start', default_value='[7.8, -1.03, 2.817]',
                              description='position of base_link at the start, m'),
        Node(package='duct_robot', executable='wheel_odometry', output='screen',
             parameters=[config, sim_time]),
        # The matrices are tiny: more threads would only wait for each other.
        Node(package='duct_robot', executable='localization', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1'},
             parameters=[config, sim_time, {
                 'walls_file': LaunchConfiguration('walls'),
                 'use_walls': value('use_walls', bool),
                 'start': value('start', list[float]),
             }]),
    ])
