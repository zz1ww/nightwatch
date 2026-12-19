from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('nightwatch_perception'),
        'config', 'params.yaml')
    sim = LaunchConfiguration('sim')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        Node(package='nightwatch_perception', executable='fake_scan_node',
             name='fake_scan_node', parameters=[cfg],
             condition=IfCondition(sim), output='screen'),
        Node(package='nightwatch_perception', executable='perception_node',
             name='perception_node', parameters=[cfg], output='screen'),
    ])
