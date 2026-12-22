# 真车模式：TF + Nav2 + 感知 + 判定 + 巡查 + 界面
#
# 前置：
#   1. micro-ROS Agent 已在 8888 端口运行，且 /odom 有频率
#   2. 雷达驱动已在 8889 端口运行，且 /scan 有频率
#   3. 已经建好地图，用 map:=/path/fishbot_map.yaml 传入，
#      或把 fishbot_map.yaml + .pgm 放到 nightwatch_bringup/maps/ 下
# 说明：
#   - robot_state_publisher 发布 base_footprint -> base_link -> laser_link
#   - odom2tf 发布 odom -> base_footprint
#   - Nav2 的 AMCL 发布 map -> odom
#   - 巡查由 patrol_node 通过 Nav2 FollowWaypoints 动作驱动，不直接发 /cmd_vel
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def _check_map_file(context):
    map_path = LaunchConfiguration('map').perform(context)
    if not os.path.exists(map_path):
        raise RuntimeError(
            '找不到地图文件: %s\n'
            '请先把 fishbot_map.yaml 和 .pgm 放到 nightwatch_bringup/maps/ 下，'
            '或用 map:=/绝对路径/fishbot_map.yaml 启动。' % map_path)
    return []


def generate_launch_description():
    bringup_dir = get_package_share_directory('nightwatch_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')

    default_map = os.path.join(bringup_dir, 'maps', 'fishbot_map.yaml')
    nav2_params = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')
    urdf_path = os.path.join(bringup_dir, 'urdf', 'fishbot.urdf')
    perception_cfg = os.path.join(
        get_package_share_directory('nightwatch_perception'), 'config', 'params.yaml')
    patrol_cfg = os.path.join(
        get_package_share_directory('nightwatch_patrol'), 'config', 'patrol.yaml')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    map_arg = DeclareLaunchArgument(
        'map', default_value=default_map,
        description='地图 yaml 的路径；建议传绝对路径')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='是否启动 RViz2 调试')

    return LaunchDescription([
        map_arg,
        rviz_arg,
        OpaqueFunction(function=_check_map_file),

        # ---- TF：base_footprint -> base_link -> laser_link ----
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
            output='screen',
        ),

        # ---- TF：odom -> base_footprint（来自 /odom）----
        Node(
            package='nightwatch_bringup',
            executable='odom2tf',
            name='odom2tf',
            output='screen',
        ),

        # ---- Nav2（map_server + AMCL + 规划/控制/行为）----
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'use_sim_time': 'false',
                'params_file': nav2_params,
                'autostart': 'true',
            }.items(),
        ),

        # ---- 夜巡业务节点 ----
        Node(
            package='nightwatch_perception',
            executable='perception_node',
            name='perception_node',
            parameters=[perception_cfg],
            output='screen',
        ),
        Node(
            package='nightwatch_behavior',
            executable='behavior_node',
            name='behavior_node',
            output='screen',
        ),
        Node(
            package='nightwatch_patrol',
            executable='patrol_node',
            name='patrol_node',
            parameters=[patrol_cfg],
            output='screen',
        ),
        Node(
            package='nightwatch_ui',
            executable='server',
            name='ui_server',
            output='screen',
        ),

        # ---- 可选：RViz2 调试 ----
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
