from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nightwatch_ui',
            executable='server',
            name='ui_server',
            output='screen',
        ),
    ])
