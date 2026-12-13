"""Lanza el simulador (opcional) y el nodo del AG con un perfil de configuración."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('pid_ga_optimo'), 'config', 'ga_params.yaml')

    args = [
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='YAML con los parámetros (ga_params, ga_rapido, '
                                          'ga_preciso o uno propio)'),
        DeclareLaunchArgument('log_level', default_value='info',
                              description='debug | info | warn | error'),
        DeclareLaunchArgument('with_simulator', default_value='true',
                              description='false si el simulador ya está en marcha'),
    ]

    simulator = Node(package='sim_pkg', executable='simulator', output='screen',
                     condition=IfCondition(LaunchConfiguration('with_simulator')))

    ga_node = Node(
        package='pid_ga_optimo', executable='ga_node', name='ga_pid_node', output='screen',
        parameters=[LaunchConfiguration('params_file')],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')])

    return LaunchDescription(args + [simulator, ga_node])
