#!/usr/bin/env python3
# 房间标注工具（负责人：P6 / P1）
#
# 用法：
#   1. 在 RViz 里用 "Publish Point" 点门的位置（话题 /clicked_point）
#   2. ros2 run nightwatch_tools label_room 302
#      （不写房间号会提示在终端输入；多房间可以连续点击）
#   3. 自动写入 zones.yaml 的 rooms：door=[x, y]，yaw 默认 0
#
# 选项：
#   --yaw 1.5708      门的朝向（rad），默认 0
#   --zones PATH      指定 zones.yaml，默认取 nightwatch_bringup 的配置

import argparse
import os
import sys
import threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
import yaml

from nightwatch_tools.zones_file import upsert_room_text


def default_zones_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(
            get_package_share_directory('nightwatch_bringup'), 'config', 'zones.yaml')
    except Exception:
        return str(Path(__file__).resolve().parents[2] /
                   'nightwatch_bringup' / 'config' / 'zones.yaml')


class LabelRoom(Node):

    def __init__(self, zones_path, room_id=None, yaw=0.0):
        super().__init__('label_room')
        self.zones_path = zones_path
        self.yaw = float(yaw)
        self.room_id = room_id
        self._stop = False
        self.create_subscription(PointStamped, '/clicked_point', self.on_point, 10)
        if self.room_id is None:
            threading.Thread(target=self._read_room_ids, daemon=True).start()
            self.get_logger().info(
                '在终端输入房间号，再到 RViz 用 Publish Point 点门的位置；'
                '输入空行退出')
        else:
            self.get_logger().info(
                '房间 %s：在 RViz 用 Publish Point 点门的位置（Ctrl+C 退出）' %
                self.room_id)

    def _read_room_ids(self):
        while rclpy.ok() and not self._stop:
            try:
                rid = input('房间号（直接回车退出）> ').strip()
            except EOFError:
                return
            if not rid:
                self._stop = True
                return
            self.room_id = rid
            self.get_logger().info('下一个点击将记到房间 %s' % rid)

    def on_point(self, msg):
        rid = self.room_id
        if not rid:
            self.get_logger().warn('还没有房间号：先输入房间号，再点门的位置')
            return
        try:
            with open(self.zones_path, encoding='utf-8') as f:
                text = f.read()
            new_text, added = upsert_room_text(
                text, rid, msg.point.x, msg.point.y, self.yaw)
            data = yaml.safe_load(new_text)
            rooms = (data or {}).get('rooms') or []
            if not any(str(r.get('id')) == str(rid) for r in rooms):
                raise ValueError('写入后未找到房间 %s' % rid)
            with open(self.zones_path, 'w', encoding='utf-8', newline='\n') as f:
                f.write(new_text)
        except Exception as exc:
            self.get_logger().error('写入 zones.yaml 失败: %s' % exc)
            return
        self.get_logger().info(
            '%s房间 %s: door=[%.3f, %.3f], yaw=%.4f -> %s' % (
                '新增' if added else '更新', rid,
                msg.point.x, msg.point.y, self.yaw, self.zones_path))


def main(argv=None):
    parser = argparse.ArgumentParser(description='用 RViz 点选标注房间门')
    parser.add_argument('room_id', nargs='?', default=None, help='房间号，如 302')
    parser.add_argument('--yaw', type=float, default=0.0, help='门的朝向（rad）')
    parser.add_argument('--zones', default=None, help='zones.yaml 路径')
    args, ros_args = parser.parse_known_args(
        argv if argv is not None else sys.argv[1:])

    rclpy.init(args=ros_args)
    node = LabelRoom(args.zones or default_zones_path(), args.room_id, args.yaw)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
