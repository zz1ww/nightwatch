#!/usr/bin/env python3
# 界面后端（负责人：P0）
# 职责：订阅 /tracks /behavior_state /events -> 内存快照 + SQLite；对前端提供 /ws 与 /api/*
#
# 线程模型：
#   - rclpy 在后台守护线程里 spin；
#   - FastAPI/uvicorn 在主线程事件循环（单进程，内存快照不跨进程）；
#   - ROS 回调只更新快照、写库、入推送队列，异常不外抛，不能卡住 spin；
#   - REST 用同步 def（FastAPI 放线程池执行），WebSocket 用 async。

import asyncio
import json
import math
import os
import threading
import time

from fastapi import Body, FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
import uvicorn

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from nightwatch_msgs.msg import BehaviorEvent, BehaviorStateArray, TrackArray
from nightwatch_ui.alert import AlertDispatcher
from nightwatch_ui.storage import ACK_LABELS, Storage, night_of

ONLINE_TIMEOUT = 2.0        # 秒：超过则 /ws 的 online=False
WS_PERIOD = 0.2             # 5 Hz
PUSH_LEVEL = 2              # L2/L3 才推送
SNAPSHOT_EVENTS = 20        # 内存里最多留多少条历史事件
WS_EVENTS = 10              # /ws 每帧最多带多少条事件


def stamp_to_epoch(stamp):
    """ROS Time -> epoch 秒；非法或 0 返回 None。"""
    try:
        sec = float(stamp.sec) + float(stamp.nanosec) / 1e9
    except (AttributeError, TypeError, ValueError):
        return None
    if not math.isfinite(sec) or sec <= 0.0:
        return None
    return sec


class Snapshot:
    """线程间共享的最新状态（WebSocket 只读这里，不查数据库）。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._tracks = []
        self._states = []
        self._events = []
        self._patrol = {}
        self._updated = 0.0

    def set_tracks(self, tracks):
        with self._lock:
            self._tracks = tracks
            self._updated = time.time()

    def set_states(self, states):
        with self._lock:
            self._states = states
            self._updated = time.time()

    def add_event(self, event):
        with self._lock:
            self._events.insert(0, event)
            del self._events[SNAPSHOT_EVENTS:]
            self._updated = time.time()

    def view(self):
        with self._lock:
            return (list(self._tracks), list(self._states),
                    list(self._events), dict(self._patrol), self._updated)


class UiBridge(Node):

    def __init__(self, snapshot, storage, alert=None):
        super().__init__('ui_bridge')
        self.snapshot = snapshot
        self.storage = storage
        self.alert = alert
        self._baseline_seen = {}    # (room, night) -> 已写入的最大折返数

        self.create_subscription(TrackArray, '/tracks', self.on_tracks, 10)
        self.create_subscription(
            BehaviorStateArray, '/behavior_state', self.on_states, 10)
        self.create_subscription(BehaviorEvent, '/events', self.on_event, 10)
        self.get_logger().info(
            'ui_bridge 启动：等待 /tracks /behavior_state /events')

    def _epoch(self, header):
        ts = stamp_to_epoch(header.stamp) if header is not None else None
        return ts if ts is not None else time.time()

    def _warn(self, what, exc):
        self.get_logger().warn('%s 失败（已忽略）: %s' % (what, exc))

    def _touch_baseline(self, room, night, reversals):
        key = (room, night)
        if reversals <= self._baseline_seen.get(key, -1):
            return
        try:
            self.storage.upsert_baseline(room, night, reversals)
            self._baseline_seen[key] = reversals
        except Exception as exc:
            self._warn('upsert_baseline', exc)

    def on_tracks(self, msg):
        ts = self._epoch(msg.header)
        night = night_of(ts)
        tracks = []
        for tr in msg.tracks:
            tracks.append({'id': int(tr.id), 'x': float(tr.x), 'y': float(tr.y),
                           'speed': float(tr.speed), 'room': str(tr.room or '')})
            try:
                self.storage.insert_track(
                    night, tr.id, tr.room, ts, tr.x, tr.y)
            except Exception as exc:
                self._warn('insert_track', exc)
        self.snapshot.set_tracks(tracks)

    def on_states(self, msg):
        ts = self._epoch(msg.header)
        night = night_of(ts)
        states = []
        for st in msg.states:
            room = str(st.room or '')
            states.append({
                'track_id': int(st.track_id), 'level': int(st.level),
                'room': room, 'zone': st.zone,
                'reversals': int(st.reversals), 'duration': float(st.duration),
                'exit_dwell': float(st.exit_dwell)})
            if room:
                # 折返为 0 也要记：该夜该房间出现过，基线样本应记 0
                self._touch_baseline(room, night, int(st.reversals))
        self.snapshot.set_states(states)

    def on_event(self, msg):
        ts = self._epoch(msg.header)
        night = night_of(ts)
        try:
            self.storage.insert_event(
                msg.event_id, night, msg.level, msg.type, msg.room,
                ts, msg.reversals, msg.duration, msg.message)
            if msg.room:
                self._touch_baseline(str(msg.room), night, int(msg.reversals))
        except Exception as exc:
            self._warn('insert_event', exc)

        clock = time.strftime('%H:%M:%S', time.localtime(ts))
        self.snapshot.add_event({
            'event_id': msg.event_id, 'level': int(msg.level),
            'type': msg.type, 'room': str(msg.room or ''),
            'reversals': int(msg.reversals), 'duration': float(msg.duration),
            'message': msg.message, 't': clock})

        if int(msg.level) >= PUSH_LEVEL and self.alert is not None:
            self.alert.push('【夜巡】%s\n%s' % (clock, msg.message))


def create_app(storage, snapshot, alert=None):
    app = FastAPI(title='夜巡 NightRound')

    @app.get('/')
    def index():
        web = os.path.join(
            get_package_share_directory('nightwatch_ui'), 'web', 'index.html')
        return FileResponse(web)

    @app.get('/api/health')
    def health():
        _, _, _, _, updated = snapshot.view()
        return {'ok': True, 'age': max(0.0, time.time() - updated)}

    @app.get('/api/nights')
    def nights():
        return storage.nights()

    @app.get('/api/night/{night}/tracks')
    def night_tracks(night: str, t0: float = None, t1: float = None,
                     ds: float = None):
        return storage.tracks(night, t0=t0, t1=t1, ds=ds)

    @app.get('/api/night/{night}/events')
    def night_events(night: str):
        return storage.events(night)

    @app.get('/api/rooms')
    def rooms():
        return storage.rooms()

    @app.post('/api/events/{event_id}/ack')
    def ack(event_id: str, payload: dict = Body(default=None)):
        # 前端可能不带请求体（只点"确认"），默认记为 normal
        label = 'normal'
        if isinstance(payload, dict) and payload.get('label') is not None:
            label = payload.get('label')
        if label not in ACK_LABELS:
            raise HTTPException(
                status_code=400,
                detail='label 必须是 normal 或 false_alarm')
        storage.ack_event(event_id, label)
        return {'ok': True}

    @app.websocket('/ws')
    async def ws(websocket: WebSocket):
        await websocket.accept()
        try:
            while True:
                tracks, states, events, patrol, updated = snapshot.view()
                payload = {
                    't': time.strftime('%H:%M:%S'),
                    'tracks': tracks,
                    'states': states,
                    'events': events[:WS_EVENTS],
                    'patrol': patrol,
                    'online': (time.time() - updated) < ONLINE_TIMEOUT,
                }
                await websocket.send_text(
                    json.dumps(payload, ensure_ascii=False))
                await asyncio.sleep(WS_PERIOD)
        except WebSocketDisconnect:
            pass
        except Exception:
            pass

    return app


def main(args=None):
    storage = Storage(os.environ.get('NIGHTWATCH_DB', 'nightwatch.db'))
    alert = AlertDispatcher()
    snapshot = Snapshot()
    app = create_app(storage, snapshot, alert)

    def spin_ros():
        rclpy.init(args=args)
        node = UiBridge(snapshot, storage, alert)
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

    threading.Thread(target=spin_ros, name='ros-spin', daemon=True).start()
    uvicorn.run(app, host='0.0.0.0', port=8000, log_level='warning')


if __name__ == '__main__':
    main()
