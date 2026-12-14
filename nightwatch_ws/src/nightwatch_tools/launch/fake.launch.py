from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='nightwatch_tools', executable='fake_publisher',
             name='fake_publisher', output='screen'),
    ])
