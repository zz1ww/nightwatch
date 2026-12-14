from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nightwatch_behavior',
            executable='behavior_node',
            name='behavior_node',
            output='screen',
        ),
    ])
