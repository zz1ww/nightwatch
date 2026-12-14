#!/usr/bin/env python3
# 巡查模块（负责人：P1）
# 职责：沿航点循环巡查；发现人就停车观察；L3 时驻守
#
# 依赖 Nav2（nav2_simple_commander）。没装 Nav2 时也能 import 通过，只是不能跑。

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nightwatch_msgs.msg import TrackArray, BehaviorStateArray

try:
    from nav2_simple_commander.robot_navigator import BasicNavigator
    HAS_NAV2 = True
except Exception:
    BasicNavigator = None
    HAS_NAV2 = False


STATE_PATROL, STATE_OBSERVE, STATE_HOLD = 1, 2, 3


class PatrolNode(Node):

    def __init__(self):
        super().__init__('patrol_node')
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub_tracks = self.create_subscription(
            TrackArray, '/tracks', self.on_tracks, 10)
        self.sub_state = self.create_subscription(
            BehaviorStateArray, '/behavior_state', self.on_state, 10)

        self.state = STATE_PATROL
        self.observe_since = None
        self.near_person = False
        self.max_level = 0

        if not HAS_NAV2:
            self.get_logger().warn('未检测到 nav2_simple_commander，仅能空跑')

        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info('patrol_node 已启动')

    def on_tracks(self, msg):
        # TODO(P1-1)：半径 3 m 内有确认轨迹 -> near_person = True
        self.near_person = False

    def on_state(self, msg):
        # TODO(P1-2)：取最大 level，L3 时进入 HOLD
        self.max_level = max([s.level for s in msg.states], default=0)

    def tick(self):
        # TODO(P1-3)：状态机
        #   PATROL  : 调 navigator.followWaypoints(航点列表)
        #   OBSERVE : 发布零速，原地观察；人离开 3 s 后回 PATROL
        #   HOLD    : L3 时原地驻守，直到护理员确认
        if self.near_person and self.state == STATE_PATROL:
            self.state = STATE_OBSERVE
            self.get_logger().info('发现目标，转入驻留观察')
        elif not self.near_person and self.state == STATE_OBSERVE:
            self.state = STATE_PATROL

        if self.state == STATE_OBSERVE:
            self.pub_cmd.publish(Twist())   # 零速 = 停车


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
