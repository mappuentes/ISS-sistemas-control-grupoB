from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pid_ga_pkg',
            executable='ga_node',
            output='screen',
        ),
    ])
