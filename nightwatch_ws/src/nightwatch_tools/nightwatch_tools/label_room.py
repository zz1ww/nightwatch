#!/usr/bin/env python3
# 房间标注工具（负责人：P6）
#
# 用法：
#   1. ros2 run nightwatch_tools label_room
#   2. 终端提示输入房间号：302
#   3. 在 RViz 里用 Publish Point 点一下地图上的门
#   4. 自动追加到 nightwatch_bringup/config/zones.yaml

import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped


class LabelRoom(Node):

    def __init__(self):
        super().__init__('label_room')
        self.create_subscription(
            PointStamped, '/clicked_point', self.on_point, 10)
        self.get_logger().info('在 RViz 中使用 Publish Point 点选门的位置')

    def on_point(self, msg):
        # TODO(P6-1)：读取终端输入的房间号
        # TODO(P6-2)：追加到 zones.yaml（door + yaw）
        self.get_logger().info(
            '收到点 (%.2f, %.2f)，TODO：写入房间号' % (msg.point.x, msg.point.y))


def main(args=None):
    rclpy.init(args=args)
    node = LabelRoom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
