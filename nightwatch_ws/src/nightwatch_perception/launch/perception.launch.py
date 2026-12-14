from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('nightwatch_perception'),
        'config', 'params.yaml')
    return LaunchDescription([
        Node(
            package='nightwatch_perception',
            executable='perception_node',
            name='perception_node',
            parameters=[cfg],
            output='screen',
        ),
    ])
