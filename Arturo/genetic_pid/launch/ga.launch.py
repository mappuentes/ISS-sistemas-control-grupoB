
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Simulador proporcionado por el profesor
        Node(
            package='sim_pkg',
            executable='simulator',
            output='screen',
        ),

        # Nuestro algoritmo genético
        Node(
            package='genetic_pid',
            executable='ga_node',
            output='screen',
        ),
    ])
