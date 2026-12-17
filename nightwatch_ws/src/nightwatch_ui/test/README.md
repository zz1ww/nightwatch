# nightwatch_ui/test —— mock 后端

`mock_server.py` 按 `docs/interfaces.md` 第 5 节的 JSON 契约提供与 `server.py` 相同的
HTTP / WebSocket 接口，数据是内置的合成数据，**不需要 ROS、不需要真车**。

用途：

- P4 自测前端"真实模式"（页面不加 `?mock=1` 打开，走真实 WebSocket + fetch 路径）
- P5 录演示视频时没有真机也能完整演示（0 人 → 折返 1→11 → L1/L2 → 出口变红 → L3 全屏红 → 回放/档案）
- P2 / P3 自查接口与前端联调

## 运行

依赖：`fastapi`、`uvicorn[standard]`、`websockets`（见仓库根目录 `requirements.txt`）

```bash
# 在仓库根目录执行
python nightwatch_ws/src/nightwatch_ui/test/mock_server.py
# 或者指定端口 / 多目标
python nightwatch_ws/src/nightwatch_ui/test/mock_server.py --port 8000
python nightwatch_ws/src/nightwatch_ui/test/mock_server.py --multi
```

然后浏览器打开 `http://127.0.0.1:8080/`（不要加 `?mock=1`）。

## 提供的接口

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/` | 返回 `nightwatch_ui/web/index.html` |
| WS | `/ws` | 5 Hz 推送 `{t, tracks, states, events, patrol, online}` |
| GET | `/api/health` | 存活检查 |
| GET | `/api/nights` | 夜列表，night 倒序 |
| GET | `/api/night/{night}/tracks` | 回放轨迹，`t` 为 epoch 秒，按 `t` 升序 |
| GET | `/api/night/{night}/events` | 事件列表，`t` 为 epoch 秒，按 `t` 升序 |
| GET | `/api/rooms` | 房间与基线，room 升序，`room=""`（未归属）最后 |
| POST | `/api/events/{event_id}/ack` | 请求 `{"label":"normal"｜"false_alarm"}`，返回 `{"ok":true}` |

说明：mock 数据中 302 房的 `pending` 随 ack 动态变化；`night` 以当班开始日（20:00 起算）命名，
历史夜固定生成最近 4 夜（昨晚 = 302 房折返 11 次 + 越过消防门线）。
