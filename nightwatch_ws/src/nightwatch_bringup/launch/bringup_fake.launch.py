# 无车模式：假数据 + 判定 + 界面
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='nightwatch_tools', executable='fake_publisher',
             name='fake_publisher', output='screen'),
        Node(package='nightwatch_behavior', executable='behavior_node',
             name='behavior_node', output='screen'),
        Node(package='nightwatch_ui', executable='server',
             name='ui_server', output='screen'),
    ])
