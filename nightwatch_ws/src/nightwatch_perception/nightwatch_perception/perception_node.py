#!/usr/bin/env python3
# 感知模块（负责人：P2）
# 职责：/scan -> /tracks
#
# 处理链：滤波 -> 背景扣除 -> 断点分割 -> 聚类 -> 腿部判定 -> 双腿配对 -> 跟踪
# 注意：/scan 的 QoS 必须用 qos_profile_sensor_data（BestEffort），否则收不到数据。

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from nightwatch_msgs.msg import Track, TrackArray


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception_node')

        # ---- 参数（一律来自 config/params.yaml，不要写死在代码里）----
        self.declare_parameter('max_range', 6.0)
        self.declare_parameter('min_range', 0.15)
        self.declare_parameter('split_dist', 0.12)
        self.declare_parameter('leg_width_min', 0.06)
        self.declare_parameter('leg_width_max', 0.45)
        self.declare_parameter('pair_dist_min', 0.20)
        self.declare_parameter('pair_dist_max', 0.60)
        self.declare_parameter('assoc_gate', 0.6)
        self.declare_parameter('confirm_hits', 3)
        self.declare_parameter('max_misses', 5)

        self.max_range = self.get_parameter('max_range').value
        self.min_range = self.get_parameter('min_range').value
        self.split_dist = self.get_parameter('split_dist').value
        self.leg_w_min = self.get_parameter('leg_width_min').value
        self.leg_w_max = self.get_parameter('leg_width_max').value

        self.sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(TrackArray, '/tracks', 10)

        self.next_id = 1
        self.tracks = []          # TODO(P2-5)：替换为 TrackT 对象列表
        self.timer = self.create_timer(0.1, self.publish)

        self.get_logger().info('perception_node 已启动，等待 /scan ...')

    # ---------------- 1. 滤波 ----------------
    def filter_points(self, scan):
        # TODO(P2-1)：转为 [(x, y, r), ...]
        #   剔除 r < min_range、r > max_range、非有限值、inf
        #   可选：与静态地图比对，只保留落在 free 栅格上的点（背景扣除）
        return []

    # ---------------- 2. 断点分割 ----------------
    def split_clusters(self, points):
        # TODO(P2-2)：相邻点欧氏距离 > split_dist 处断开
        #   返回 [[p0, p1, ...], [p0, ...], ...]
        return []

    # ---------------- 3. 腿部判定 ----------------
    def is_leg(self, cluster):
        # TODO(P2-3)：簇宽 = 首尾点距离；宽在 [leg_w_min, leg_w_max] 且点数 >= 3
        #   注意：长裙/病号服会让宽度偏大，上限放宽到 0.45
        return False

    # ---------------- 4. 双腿配对 ----------------
    def pair_legs(self, legs):
        # TODO(P2-4)：两腿间距 0.2~0.6 m 且距离相近 -> 一个人
        #   助行器/轮椅单独处理，不要当腿
        return []

    # ---------------- 5. 跟踪 ----------------
    def update_tracks(self, people, stamp):
        # TODO(P2-5)：卡尔曼（状态 x,y,vx,vy）+ 匈牙利关联
        #   关联门限 assoc_gate；连续 confirm_hits 帧确认；连续 max_misses 帧删除
        #   输出 nightwatch_msgs/Track 列表
        return []

    def on_scan(self, msg):
        points = self.filter_points(msg)
        clusters = self.split_clusters(points)
        legs = [c for c in clusters if self.is_leg(c)]
        people = self.pair_legs(legs)
        self.tracks = self.update_tracks(people, msg.header.stamp)

    def publish(self):
        out = TrackArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        out.tracks = self.tracks
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
