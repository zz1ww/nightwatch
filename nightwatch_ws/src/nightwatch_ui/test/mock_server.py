#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
夜巡 NightRound —— mock 后端（自测 / 演示工具，不依赖 ROS）

用途：
  - 在 P0 的 nightwatch_ui/server.py 之外，按 docs/interfaces.md 第 5 节的
    JSON 契约提供同样的 HTTP / WebSocket 接口；
  - P4 自测前端“真实模式”（页面不加 ?mock=1 打开）；
  - P2/P3 自查 / P5 录视频时没有真机也可以完整演示。

用法（在仓库根目录或本目录执行均可）：
    python nightwatch_ws/src/nightwatch_ui/test/mock_server.py
    python nightwatch_ws/src/nightwatch_ui/test/mock_server.py --port 8000
    python nightwatch_ws/src/nightwatch_ui/test/mock_server.py --multi   # 多目标

然后浏览器打开： http://127.0.0.1:8080/
（不要加 ?mock=1 —— 加了就是页面内置的假数据，不走本服务）

提供的接口（与 docs/interfaces.md 第 5 节一致）：
    GET  /                             前端页面 web/index.html
    WS   /ws                           5 Hz 推 {t, tracks, states, events, patrol, online}
    GET  /api/health
    GET  /api/nights                   night 倒序
    GET  /api/night/{night}/tracks     t 为 epoch 秒，按 t 升序
    GET  /api/night/{night}/events     t 为 epoch 秒（与 tracks 同一基准），按 t 升序
    GET  /api/rooms                    room 升序，room=""（未归属）排最后
    POST /api/events/{event_id}/ack    请求 {"label": "normal"|"false_alarm"} → {"ok": true}
"""

import argparse
import asyncio
import json
import math
import time
from contextlib import asynccontextmanager
from datetime import datetime, timedelta
from pathlib import Path

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
import uvicorn

# 本文件位于 nightwatch_ui/test/，页面在 nightwatch_ui/web/index.html
INDEX_HTML = Path(__file__).resolve().parent.parent / "web" / "index.html"

# ---------------- 场景常量（对齐 zones.yaml / rules.yaml） ----------------
X_MIN, X_MAX = 4.0, 12.0          # 徘徊范围
EXIT_ZONE_X = 22.2                # 出口区左边界
DOOR_LINE_X = 22.9                # 消防门线
EXIT_STOP_X = 23.5
WALK_SPEED = 2.0                  # mock 加速，方便预览
IDLE_SEC, EXIT_HOLD_SEC = 4.0, 10.0

L1_REV, L2_REV = 5, 10
L2_EXIT_DWELL, L3_EXIT_DWELL = 20.0, 60.0


# ---------------- 历史夜数据（回放页 / 档案页） ----------------
def _gen_walk(t0, x_start, direction, x_min, x_max, reversals, speed=0.8):
    pts = []
    t, x, d, rev = t0, x_start, direction, 0
    pts.append((t, x))
    guard = 0
    while rev < reversals and guard < 20000:
        guard += 1
        t += 1.0
        x += d * speed
        if x <= x_min and d < 0:
            x, d, rev = x_min, 1, rev + 1
        elif x >= x_max and d > 0:
            x, d, rev = x_max, -1, rev + 1
        pts.append((t, x))
    return pts


def _gen_302(t0):
    """昨晚 302 房：折返 11 次后走向消防门并越过门线，在出口区停留 20 s。"""
    pts, rev_times = [], []
    t, x, d, rev = t0, 4.2, -1, 0
    cross_t = None
    pts.append((t, x))
    guard = 0
    while rev < 11 and guard < 20000:
        guard += 1
        t += 1.0
        x += d * 0.8
        if x <= 3.2 and d < 0:
            x, d, rev = 3.2, 1, rev + 1
            rev_times.append(t)
        elif x >= 14.8 and d > 0:
            x, d, rev = 14.8, -1, rev + 1
            rev_times.append(t)
        pts.append((t, x))
    while x < EXIT_STOP_X and guard < 20000:
        guard += 1
        t += 1.0
        x = min(EXIT_STOP_X, x + 0.8)
        if cross_t is None and x >= DOOR_LINE_X:
            cross_t = t
        pts.append((t, x))
    for _ in range(20):
        t += 1.0
        pts.append((t, x))
    return pts, rev_times, cross_t


def _fmt(ts):
    return datetime.fromtimestamp(ts).strftime("%H:%M:%S")


def build_nights():
    """最近 4 夜；昨晚 = 302 房 11 次折返 + 越过门线。"""
    out = []
    base = datetime.now().replace(hour=23, minute=40, second=0, microsecond=0)
    specs = [  # (几天前, 折返次数, 是否出门)
        (1, 11, True),
        (2, 2, False),
        (3, 2, False),
        (4, 1, False),
    ]
    for days_ago, rev, go_exit in specs:
        day = base - timedelta(days=days_ago)
        t0 = day.timestamp()
        night = day.strftime("%Y-%m-%d")
        rows, events = [], []
        if go_exit:
            pts, rev_times, cross_t = _gen_302(t0)
            for t, x in pts:
                rows.append({"track_id": 1, "room": "302", "t": t, "x": x, "y": 0.5})
            # 301 房同一夜较早的一次正常起夜
            for t, x in _gen_walk(t0 - 900, 1.2, -1, 0.6, 9.0, 1):
                rows.append({"track_id": 2, "room": "301", "t": t, "x": x, "y": 0.5})
            events = [
                {"event_id": f"mock-{night}-1", "level": 1, "type": "wander",
                 "track_id": 1, "room": "302", "reversals": 5,
                 "duration": rev_times[4] - t0, "t": rev_times[4],
                 "message": f"L1 302 房 折返 5 次，已持续 {round(rev_times[4] - t0)} 秒"},
                {"event_id": f"mock-{night}-2", "level": 2, "type": "wander",
                 "track_id": 1, "room": "302", "reversals": 10,
                 "duration": rev_times[9] - t0, "t": rev_times[9],
                 "message": f"L2 302 房 折返 10 次，已持续 {round(rev_times[9] - t0)} 秒"},
                {"event_id": f"mock-{night}-3", "level": 3, "type": "cross_line",
                 "track_id": 1, "room": "302", "reversals": 11,
                 "duration": cross_t - t0, "t": cross_t,
                 "message": "L3 302 房 已越过消防门线，请立即查看"},
            ]
        else:
            for t, x in _gen_walk(t0, 4.2, -1, 3.2, 12.0, rev):
                rows.append({"track_id": 1, "room": "302", "t": t, "x": x, "y": 0.5})
        events.sort(key=lambda e: e["t"])
        out.append({"night": night, "tracks": rows, "events": events})
    return out


NIGHTS = build_nights()
NIGHT_BY_NAME = {n["night"]: n for n in NIGHTS}

ROOMS = [
    {"room": "301", "last_night_reversals": 1, "baseline": 1.0, "nights": 2,
     "baseline_ready": False, "pending": False},
    {"room": "302", "last_night_reversals": 11, "baseline": 2.0, "nights": 5,
     "baseline_ready": True, "pending": True},   # 最近一夜有 level>=2 未 ack 事件，动态计算
    {"room": "303", "last_night_reversals": 0, "baseline": 0.0, "nights": 6,
     "baseline_ready": True, "pending": False},
    {"room": "304", "last_night_reversals": 2, "baseline": None, "nights": 1,
     "baseline_ready": False, "pending": True},
    # 契约：room=""（未归属）排最后，baseline=null、baseline_ready=false
    {"room": "", "last_night_reversals": 0, "baseline": None, "nights": 0,
     "baseline_ready": False, "pending": False},
]


# ---------------- 实时模拟（/ws） ----------------
class LiveSim:
    def __init__(self, multi=False):
        self.multi = multi
        self.phase = "idle"
        self.phase_since = time.monotonic()
        self.x, self.y, self.dir = 4.2, 0.5, -1
        self.reversals = 0
        self.exit_dwell = 0.0
        self.crossed = False
        self.first_seen = 0.0
        self.last_level = 0
        self.events = []
        self.cycle = 0
        self._last_tick = time.monotonic()
        # 第二个目标（--multi）：301 房，独立来回走
        self.x2, self.dir2 = 2.0, 1
        self.rev2 = 0

    def _reset(self, now):
        self.cycle += 1
        self.phase, self.phase_since = "wander", now
        self.x, self.y, self.dir = 4.2, 0.5, -1
        self.reversals, self.exit_dwell, self.crossed = 0, 0.0, False
        self.last_level = 0
        self.events = []
        self.first_seen = time.time()
        self.x2, self.dir2, self.rev2 = 2.0, 1, 0

    @staticmethod
    def _level(reversals, exit_dwell, crossed):
        if crossed:
            return 3, "cross_line"
        if exit_dwell >= L3_EXIT_DWELL:
            return 3, "exit_dwell"
        if exit_dwell >= L2_EXIT_DWELL:
            return 2, "exit_dwell"
        if reversals >= L2_REV:
            return 2, "reversals"
        if reversals >= L1_REV:
            return 1, "reversals"
        return 0, "normal"

    def _make_event(self, level, reason, state):
        room = state["room"] or "未归属"
        if reason == "cross_line":
            etype = "cross_line"
            msg = f"L{level} {room} 房 已越过消防门线，请立即查看"
        elif reason == "exit_dwell":
            etype = "exit"
            msg = f"L{level} {room} 房 在出口区停留 {round(state['exit_dwell'])} 秒"
        else:
            etype = "wander"
            msg = f"L{level} {room} 房 折返 {state['reversals']} 次，已持续 {round(state['duration'])} 秒"
        return {
            "event_id": f"live-{self.cycle}-{len(self.events) + 1}",
            "level": level, "type": etype, "track_id": state["track_id"],
            "room": state["room"], "reversals": state["reversals"],
            "duration": state["duration"], "message": msg, "t": _fmt(time.time()),
        }

    def tick(self, now):
        dt = max(0.0, min(0.5, now - self._last_tick))
        self._last_tick = now

        if self.phase == "idle":
            if now - self.phase_since >= IDLE_SEC:
                self._reset(now)
        elif self.phase == "wander":
            self.x += self.dir * WALK_SPEED * dt
            if self.x <= X_MIN and self.dir < 0:
                self.x, self.dir = X_MIN, 1
                self.reversals += 1
            elif self.x >= X_MAX and self.dir > 0:
                self.x, self.dir = X_MAX, -1
                self.reversals += 1
            if self.reversals >= 11:
                self.phase, self.phase_since = "to_exit", now
        elif self.phase == "to_exit":
            self.x = min(EXIT_STOP_X, self.x + WALK_SPEED * dt)
            if self.x >= DOOR_LINE_X:
                self.crossed = True
            if self.x >= EXIT_STOP_X:
                self.phase, self.phase_since = "exit", now
        elif self.phase == "exit":
            self.exit_dwell += dt
            if now - self.phase_since >= EXIT_HOLD_SEC:
                self.phase, self.phase_since = "idle", now
                self.events = []

        tracks, states = [], []
        if self.phase != "idle":
            x = self.x
            zone = ("exit_fire" if x >= EXIT_ZONE_X
                    else ("rest_area" if 15.0 <= x <= 16.4 else "corridor"))
            level, reason = self._level(self.reversals, self.exit_dwell, self.crossed)
            duration = max(0.0, time.time() - self.first_seen)
            vx = WALK_SPEED if self.phase == "to_exit" else (self.dir * WALK_SPEED if self.phase == "wander" else 0.0)
            st = {
                "track_id": 1, "level": level, "room": "302", "zone": zone,
                "reversals": self.reversals, "duration": duration,
                "exit_dwell": self.exit_dwell, "flags": 0,
            }
            states.append(st)
            tracks.append({
                "id": 1, "x": x, "y": self.y, "vx": vx, "vy": 0.0,
                "speed": abs(vx), "heading": 0.0 if vx >= 0 else math.pi, "room": "302",
            })
            if level > self.last_level:
                self.events.append(self._make_event(level, reason, st))
            self.last_level = level

            if self.multi:
                # 第二个人：301 房，在 2.0~10.0 m 之间慢慢走，不参与报警
                self.x2 += self.dir2 * 1.2 * dt
                if self.x2 >= 10.0 and self.dir2 > 0:
                    self.x2, self.dir2 = 10.0, -1
                    self.rev2 += 1
                elif self.x2 <= 2.0 and self.dir2 < 0:
                    self.x2, self.dir2 = 2.0, 1
                    self.rev2 += 1
                states.append({
                    "track_id": 2, "level": 0, "room": "301", "zone": "corridor",
                    "reversals": self.rev2, "duration": duration, "exit_dwell": 0.0,
                    "flags": 0,
                })
                tracks.append({
                    "id": 2, "x": self.x2, "y": 0.32,
                    "vx": self.dir2 * 1.2, "vy": 0.0, "speed": 1.2,
                    "heading": 0.0 if self.dir2 > 0 else math.pi, "room": "301",
                })

        if states:
            top = max(states, key=lambda s: (s["level"], s["reversals"]))
            patrol_state = "L3 驻守" if top["level"] >= 3 else "驻留观察"
        else:
            patrol_state = "巡查中"

        return {
            "t": _fmt(time.time()),
            "tracks": tracks,
            "states": states,
            "events": list(reversed(self.events))[:10],
            "patrol": {"state": patrol_state},
            "online": True,
        }


SIM = LiveSim()
ACKED = {}   # event_id -> "normal" | "false_alarm"


@asynccontextmanager
async def lifespan(app):
    async def loop():
        while True:
            try:
                SIM.tick(time.monotonic())
            except Exception as exc:  # 模拟器出错不影响接口存活
                print("[mock_server] sim error:", exc)
            await asyncio.sleep(0.1)
    task = asyncio.create_task(loop())
    try:
        yield
    finally:
        task.cancel()


app = FastAPI(title="夜巡 NightRound · mock backend (P4 自测)", lifespan=lifespan)


@app.get("/")
def index():
    return FileResponse(INDEX_HTML)


@app.get("/api/health")
def health():
    return {"ok": True, "age": 0.0, "mock_server": True}


@app.get("/api/nights")
def nights():
    return JSONResponse([
        {"night": n["night"], "events": len(n["events"]),
         "max_level": max([e["level"] for e in n["events"]], default=0)}
        for n in NIGHTS
    ])


@app.get("/api/night/{night}/tracks")
def night_tracks(night: str):
    n = NIGHT_BY_NAME.get(night)
    return JSONResponse(n["tracks"] if n else [])


@app.get("/api/night/{night}/events")
def night_events(night: str):
    n = NIGHT_BY_NAME.get(night)
    return JSONResponse(n["events"] if n else [])


@app.get("/api/rooms")
def rooms():
    # pending 动态计算：302 房最近一夜存在 level>=2 且未 ack 的事件
    latest = NIGHTS[0]["events"] if NIGHTS else []
    out = []
    for r in ROOMS:
        item = dict(r)
        if item["room"] == "302":
            item["pending"] = any(
                e["level"] >= 2 and e["event_id"] not in ACKED for e in latest)
        out.append(item)
    return JSONResponse(out)


@app.post("/api/events/{event_id}/ack")
async def ack(event_id: str, request: Request):
    label = "normal"
    try:
        body = await request.json()
        if isinstance(body, dict) and body.get("label") in ("normal", "false_alarm"):
            label = body["label"]
    except Exception:
        pass
    ACKED[event_id] = label
    print(f"[mock_server] ack: {event_id} label={label} (total {len(ACKED)})")
    return {"ok": True}


@app.websocket("/ws")
async def ws(websocket: WebSocket):
    await websocket.accept()
    try:
        while True:
            await websocket.send_text(json.dumps(SIM.tick(time.monotonic()), ensure_ascii=False))
            await asyncio.sleep(0.2)
    except WebSocketDisconnect:
        pass
    except Exception:
        pass


def main():
    parser = argparse.ArgumentParser(description="夜巡 P4 前端自测用 mock 后端")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--multi", action="store_true", help="额外模拟第二个走廊目标（测试多目标 UI）")
    args = parser.parse_args()
    global SIM
    SIM = LiveSim(multi=args.multi)
    print(f"[mock_server] 页面: http://127.0.0.1:{args.port}/  (multi={args.multi})")
    print(f"[mock_server] 只读页面文件: {INDEX_HTML}")
    uvicorn.run(app, host="127.0.0.1", port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
