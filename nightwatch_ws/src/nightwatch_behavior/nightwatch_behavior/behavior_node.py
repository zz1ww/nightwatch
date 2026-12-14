#!/usr/bin/env python3
# 判定模块（负责人：P3）
# 职责：/tracks -> /behavior_state (5 Hz) + /events（跃迁时）

import uuid

import rclpy
from rclpy.node import Node
import yaml
from ament_index_python.packages import get_package_share_directory
import os

from nightwatch_msgs.msg import (
    TrackArray, BehaviorState, BehaviorStateArray, BehaviorEvent)

from nightwatch_behavior.rule_engine import level_of, count_reversals
from nightwatch_behavior.zone_manager import ZoneManager


class BehaviorNode(Node):

    def __init__(self):
        super().__init__('behavior_node')

        # ---- 加载规则 ----
        share = get_package_share_directory('nightwatch_behavior')
        with open(os.path.join(share, 'config', 'rules.yaml'), 'r', encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)['rules']

        # TODO(P3-5)：从 nightwatch_bringup/share 加载 zones.yaml
        self.zones = ZoneManager({'zones': [], 'rooms': [], 'door_lines': []})

        self.sub = self.create_subscription(
            TrackArray, '/tracks', self.on_tracks, 10)
        self.pub_state = self.create_publisher(
            BehaviorStateArray, '/behavior_state', 10)
        self.pub_event = self.create_publisher(BehaviorEvent, '/events', 10)

        self.tracks = []          # 最新一帧轨迹
        self.memory = {}          # track_id -> {reversals, first_seen, ...}
        self.last_level = {}      # track_id -> 上一次的等级

        self.timer = self.create_timer(0.2, self.evaluate)
        self.get_logger().info('behavior_node 已启动，等待 /tracks ...')

    def on_tracks(self, msg):
        self.tracks = msg.tracks

    def evaluate(self):
        stamp = self.get_clock().now().to_msg()
        out = BehaviorStateArray()
        out.header.stamp = stamp
        out.header.frame_id = 'map'

        for tr in self.tracks:
            mem = self.memory.setdefault(tr.id, {
                'reversals': 0, 'first_seen': self.now_sec(), 'still': 0.0,
                'exit_dwell': 0.0,
            })

            # TODO(P3-6)：更新折返计数（需要保存最近 N 秒的 s 序列）
            # TODO(P3-7)：更新静止时长、出口停留时长
            zone = self.zones.zone_of(tr.x, tr.y)
            in_rest = zone.startswith('rest')
            still = mem['still']
            crossed = False

            level, reason = level_of(
                mem['reversals'], mem['exit_dwell'], still, in_rest,
                crossed, self.cfg)

            st = BehaviorState()
            st.track_id = tr.id
            st.level = level
            st.room = tr.room
            st.zone = zone
            st.reversals = mem['reversals']
            st.duration = float(self.now_sec() - mem['first_seen'])
            st.exit_dwell = mem['exit_dwell']
            st.flags = 0 if tr.room else 1
            out.states.append(st)

            # ---- 等级跃迁才发事件 ----
            if level > self.last_level.get(tr.id, 0):
                self.emit_event(stamp, st, reason)

            self.last_level[tr.id] = level

        self.pub_state.publish(out)

    def emit_event(self, stamp, st, reason):
        ev = BehaviorEvent()
        ev.header.stamp = stamp
        ev.header.frame_id = 'map'
        ev.event_id = str(uuid.uuid4())
        ev.level = st.level
        ev.type = {'cross_line': 'cross_line', 'exit_dwell': 'exit',
                   'reversals': 'wander', 'still': 'still'}.get(reason, 'wander')
        ev.track_id = st.track_id
        ev.room = st.room
        ev.reversals = st.reversals
        ev.duration = st.duration
        ev.message = '%s %s 折返%d次 %.0f秒' % (
            'L%d' % st.level, st.room or '未归属', st.reversals, st.duration)
        self.pub_event.publish(ev)
        self.get_logger().warn(ev.message)

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
