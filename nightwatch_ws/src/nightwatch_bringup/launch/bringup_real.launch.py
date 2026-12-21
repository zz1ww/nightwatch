# 真车模式：感知 + 判定 + 巡查 + 界面
# 前提：micro-ROS Agent 已启动，/scan 与 /odom 有频率，地图已加载
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    perception_cfg = os.path.join(
        get_package_share_directory('nightwatch_perception'), 'config', 'params.yaml')
    return LaunchDescription([
        Node(package='nightwatch_perception', executable='perception_node',
             name='perception_node', parameters=[perception_cfg], output='screen'),
        Node(package='nightwatch_behavior', executable='behavior_node',
             name='behavior_node', output='screen'),
        Node(package='nightwatch_patrol', executable='patrol_node',
             name='patrol_node', output='screen'),
        Node(package='nightwatch_ui', executable='server',
             name='ui_server', output='screen'),
    ])
