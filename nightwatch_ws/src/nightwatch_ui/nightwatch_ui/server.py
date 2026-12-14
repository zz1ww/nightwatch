#!/usr/bin/env python3
# 界面后端（负责人：P0）
# 职责：订阅所有话题 -> 通过 WebSocket 推给浏览器；提供回放/档案 REST 接口
#
# 线程模型：
#   - rclpy 在后台线程里 spin
#   - FastAPI/asyncio 在主线程
#   - ROS 回调只更新快照字典，不阻塞、不做 IO

import asyncio
import json
import os
import threading
import time

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
import uvicorn

import rclpy
from rclpy.node import Node
from nightwatch_msgs.msg import TrackArray, BehaviorStateArray, BehaviorEvent

from ament_index_python.packages import get_package_share_directory


class Snapshot:
    """线程间共享的最新状态"""
    def __init__(self):
        self.tracks = []
        self.states = []
        self.events = []
        self.patrol = {}
        self.updated = 0.0


SNAP = Snapshot()


class UiBridge(Node):

    def __init__(self):
        super().__init__('ui_bridge')
        self.create_subscription(TrackArray, '/tracks', self.on_tracks, 10)
        self.create_subscription(
            BehaviorStateArray, '/behavior_state', self.on_states, 10)
        self.create_subscription(BehaviorEvent, '/events', self.on_event, 10)

    def on_tracks(self, msg):
        SNAP.tracks = [{'id': t.id, 'x': t.x, 'y': t.y,
                        'speed': t.speed, 'room': t.room} for t in msg.tracks]
        SNAP.updated = time.time()

    def on_states(self, msg):
        SNAP.states = [{'track_id': s.track_id, 'level': s.level,
                        'room': s.room, 'zone': s.zone,
                        'reversals': s.reversals, 'duration': s.duration,
                        'exit_dwell': s.exit_dwell} for s in msg.states]

    def on_event(self, msg):
        SNAP.events.insert(0, {
            'event_id': msg.event_id, 'level': msg.level, 'type': msg.type,
            'room': msg.room, 'reversals': msg.reversals,
            'duration': msg.duration, 'message': msg.message,
            't': time.strftime('%H:%M:%S'),
        })
        del SNAP.events[20:]


def spin_ros():
    rclpy.init()
    node = UiBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


app = FastAPI(title='夜巡 NightRound')


@app.get('/')
def index():
    web = os.path.join(get_package_share_directory('nightwatch_ui'), 'web', 'index.html')
    return FileResponse(web)


@app.get('/api/health')
def health():
    return {'ok': True, 'age': time.time() - SNAP.updated}


# TODO(P0-1)：以下接口先返回空，等数据库接上再实现
@app.get('/api/nights')
def nights():
    return JSONResponse([])


@app.get('/api/night/{night}/tracks')
def night_tracks(night: str):
    return JSONResponse([])


@app.get('/api/night/{night}/events')
def night_events(night: str):
    return JSONResponse([])


@app.get('/api/rooms')
def rooms():
    return JSONResponse([])


@app.post('/api/events/{event_id}/ack')
def ack(event_id: str):
    # TODO(P0-2)：写数据库 + 反馈给基线
    return {'ok': True}


@app.websocket('/ws')
async def ws(websocket: WebSocket):
    await websocket.accept()
    try:
        while True:
            payload = {
                't': time.strftime('%H:%M:%S'),
                'tracks': SNAP.tracks,
                'states': SNAP.states,
                'events': SNAP.events[:10],
                'patrol': SNAP.patrol,
                'online': (time.time() - SNAP.updated) < 2.0,
            }
            await websocket.send_text(json.dumps(payload, ensure_ascii=False))
            await asyncio.sleep(0.2)
    except WebSocketDisconnect:
        pass


def main(args=None):
    threading.Thread(target=spin_ros, daemon=True).start()
    uvicorn.run(app, host='0.0.0.0', port=8000, log_level='warning')


if __name__ == '__main__':
    main()
