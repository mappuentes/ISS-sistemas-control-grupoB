"""Lanza el simulador y el nodo del algoritmo genético con sus parámetros."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('ga_pid_pkg'), 'config', 'ga_params.yaml')

    params_arg = DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description='YAML con los parámetros del algoritmo genético')
    log_arg = DeclareLaunchArgument(
        'log_level', default_value='info', description='debug | info | warn | error')

    simulator = Node(package='sim_pkg', executable='simulator', output='screen')

    ga_node = Node(
        package='ga_pid_pkg', executable='ga_node', name='ga_pid_node', output='screen',
        parameters=[LaunchConfiguration('params_file')],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')])

    return LaunchDescription([params_arg, log_arg, simulator, ga_node])
