#!/usr/bin/env python3
# 判定模块（负责人：P3）
# 职责：/tracks -> /behavior_state (5 Hz) + /events（跃迁时）
#
# 计时策略：
# - 业务时间（duration / 静止 / 出口停留 / 折返）只使用 /tracks 的 header.stamp；
# - 轨迹超时使用节点本机单调时钟，因为“没有收到消息”本身没有 header.stamp。

import os
import time
import uuid

import rclpy
from rclpy.node import Node
import yaml
from ament_index_python.packages import get_package_share_directory

from nightwatch_msgs.msg import (
    TrackArray, BehaviorState, BehaviorStateArray, BehaviorEvent)

from nightwatch_behavior.behavior_utils import (
    clamp_dt, event_type_for, finite_float, is_still_speed,
    should_emit_event, stamp_to_sec)
from nightwatch_behavior.rule_engine import ReversalCounter, level_of
from nightwatch_behavior.zone_manager import ZoneManager


def _as_float(value, default):
    result = finite_float(value)
    return default if result is None else result


class BehaviorNode(Node):

    def __init__(self):
        super().__init__('behavior_node')

        # ---- 加载规则与参数 ----
        share = get_package_share_directory('nightwatch_behavior')
        rules_path = os.path.join(share, 'config', 'rules.yaml')
        with open(rules_path, 'r', encoding='utf-8') as f:
            raw_rules = yaml.safe_load(f) or {}
        self.cfg = raw_rules.get('rules') or {}
        self.params = raw_rules.get('params') or {}
        if not all(key in self.cfg for key in ('L1', 'L2', 'L3')):
            raise RuntimeError('rules.yaml 缺少 rules.L1/L2/L3')

        self.alert_dedup_window = max(
            0.0, _as_float(raw_rules.get('alert_dedup_window'), 1800.0))
        self.still_speed = max(
            0.0, _as_float(self.params.get('still_speed'), 0.10))
        self.track_timeout = max(
            0.0, _as_float(self.params.get('track_timeout'), 1.0))
        self.eval_dt_max = max(
            0.0, _as_float(self.params.get('eval_dt_max'), 0.5))
        room_max_dist = max(
            0.0, _as_float(self.params.get('room_max_dist'), 5.0))

        # ---- 加载 zones.yaml（P1 的 nightwatch_bringup 包）----
        bringup_share = get_package_share_directory('nightwatch_bringup')
        zones_path = os.path.join(bringup_share, 'config', 'zones.yaml')
        with open(zones_path, 'r', encoding='utf-8') as f:
            zones_data = yaml.safe_load(f) or {}
        self.zones = ZoneManager(zones_data, room_max_dist=room_max_dist)

        self.sub = self.create_subscription(
            TrackArray, '/tracks', self.on_tracks, 10)
        self.pub_state = self.create_publisher(
            BehaviorStateArray, '/behavior_state', 10)
        self.pub_event = self.create_publisher(BehaviorEvent, '/events', 10)

        self.tracks = []          # 最新一帧轨迹
        self.memory = {}          # track_id -> 每条轨迹的累计状态
        self._warn_times = {}     # 异常日志限频

        self.timer = self.create_timer(0.2, self.evaluate)
        self.get_logger().info(
            'behavior_node 已启动: zones=%d rooms=%d door_lines=%d '
            'still_speed=%.2f timeout=%.1fs dedup=%.0fs' % (
                len(self.zones.zones), len(self.zones.rooms),
                len(self.zones.door_lines), self.still_speed,
                self.track_timeout, self.alert_dedup_window))

    def on_tracks(self, msg):
        stamp = stamp_to_sec(msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp is None:
            self._warn_throttled(
                'bad_stamp',
                '收到 header.stamp 为 0/非法的 /tracks，本帧忽略')
            return

        self.tracks = list(msg.tracks)
        arrival = time.monotonic()
        for tr in self.tracks:
            self._update_track(tr, stamp, arrival)

    def _new_memory(self, stamp, arrival):
        return {
            'first_seen': stamp,
            'last_seen': stamp,
            'last_arrival_wall': arrival,
            'last_xy': None,
            'crossed_latched': False,
            'reversal_counter': ReversalCounter(self.params),
            'still': 0.0,
            'exit_dwell': 0.0,
            'zone': '',
            'room': '',
            'last_level': 0,
            'event_window': {},
        }

    def _update_track(self, tr, stamp, arrival):
        tid = tr.id
        mem = self.memory.get(tid)
        # 节点在 evaluate 里也会清理；这里再判一次，避免定时器还没跑时
        # 同 ID 轨迹把旧累计量带过来。
        if (mem is not None and
                arrival - mem['last_arrival_wall'] > self.track_timeout):
            mem = None

        if mem is None:
            mem = self._new_memory(stamp, arrival)
            self.memory[tid] = mem
            dt = 0.0
        else:
            if stamp <= mem['last_seen']:
                self._warn_throttled(
                    'bad_stamp',
                    '轨迹 %d 的 header.stamp 未递增（%.3f -> %.3f），本帧跳过'
                    % (tid, mem['last_seen'], stamp))
                return
            raw_dt = stamp - mem['last_seen']
            if self.eval_dt_max > 0.0 and raw_dt > self.eval_dt_max + 1e-9:
                self._warn_throttled(
                    'big_dt',
                    '轨迹 %d 的 header.stamp 跳变 %.2f s，累计 dt 截断为 %.2f s'
                    % (tid, raw_dt, self.eval_dt_max))
            dt = clamp_dt(mem['last_seen'], stamp, self.eval_dt_max)
            mem['last_seen'] = stamp
            mem['last_arrival_wall'] = arrival

        x = finite_float(tr.x)
        y = finite_float(tr.y)
        zone = ''
        if x is None or y is None:
            self._warn_throttled(
                'bad_xy', '轨迹 %d 坐标非法，跳过区域/门线/折返更新' % tid)
        else:
            cur = (x, y)
            if (mem['last_xy'] is not None and
                    self.zones.crossed_line(mem['last_xy'], cur)):
                mem['crossed_latched'] = True
            mem['last_xy'] = cur
            zone = self.zones.zone_of(x, y)
            mem['reversal_counter'].add(
                stamp, self.zones.project_s(x, y))
        mem['zone'] = zone

        if is_still_speed(tr.speed, self.still_speed):
            mem['still'] += dt
        else:
            mem['still'] = 0.0

        if self.zones.zone_type(zone) == 'exit':
            mem['exit_dwell'] += dt

        room = str(tr.room).strip() if tr.room is not None else ''
        if not room and x is not None and y is not None:
            room = self.zones.room_of(x, y)
        mem['room'] = room

    def evaluate(self):
        now = self.get_clock().now()
        stamp = now.to_msg()
        wall = time.monotonic()
        out = BehaviorStateArray()
        out.header.stamp = stamp
        out.header.frame_id = 'map'

        # 清理超时轨迹：用节点本机接收时间，不用 header.stamp
        for tid in list(self.memory.keys()):
            if wall - self.memory[tid]['last_arrival_wall'] > self.track_timeout:
                del self.memory[tid]

        event_now = stamp_to_sec(stamp.sec, stamp.nanosec)
        if event_now is None:
            event_now = now.nanoseconds / 1e9

        for tr in self.tracks:
            mem = self.memory.get(tr.id)
            if mem is None:
                continue

            zone = mem['zone']
            in_rest = self.zones.zone_type(zone) == 'rest'
            reversals = mem['reversal_counter'].count
            level, reason = level_of(
                reversals, mem['exit_dwell'], mem['still'], in_rest,
                mem['crossed_latched'], self.cfg)

            st = BehaviorState()
            st.track_id = tr.id
            st.level = level
            st.room = mem['room']
            st.zone = zone
            st.reversals = int(min(65535, max(0, reversals)))
            st.duration = float(max(0.0, mem['last_seen'] - mem['first_seen']))
            st.exit_dwell = float(max(0.0, mem['exit_dwell']))
            # bit0: 未归属房间；bit1 基线缺失待与 P0 确认，暂不置位
            st.flags = 0 if mem['room'] else 1
            out.states.append(st)

            # ---- 等级跃迁才发事件；同轨迹同 type 同 level 30 分钟内去重 ----
            if level > mem['last_level']:
                etype = event_type_for(reason)
                key = (int(tr.id), etype, int(level))
                if should_emit_event(mem['event_window'], key, event_now,
                                     self.alert_dedup_window):
                    self.emit_event(stamp, st, reason, mem['still'])
            mem['last_level'] = level

        self.pub_state.publish(out)

    def emit_event(self, stamp, st, reason, still_time=0.0):
        ev = BehaviorEvent()
        ev.header.stamp = stamp
        ev.header.frame_id = 'map'
        ev.event_id = str(uuid.uuid4())
        ev.level = st.level
        ev.type = event_type_for(reason)
        ev.track_id = st.track_id
        ev.room = st.room
        ev.reversals = st.reversals
        ev.duration = st.duration
        if reason == 'cross_line':
            detail = '越过门线'
        elif reason == 'exit_dwell':
            detail = '出口区累计停留%.0f秒' % st.exit_dwell
        elif reason == 'reversals':
            detail = '折返%d次' % st.reversals
        elif reason == 'still':
            detail = '走廊静止%.0f秒' % still_time
        else:
            detail = '异常状态'
        ev.message = '%s %s %s 已观察%.0f秒' % (
            'L%d' % st.level, st.room or '未归属', detail, st.duration)
        self.pub_event.publish(ev)
        self.get_logger().warn(ev.message)

    def _warn_throttled(self, key, text, period=5.0):
        now = time.monotonic()
        last = self._warn_times.get(key)
        if last is not None and now - last < period:
            return
        self._warn_times[key] = now
        self.get_logger().warn(text)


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
