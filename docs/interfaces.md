# 接口定义 v1.0（已冻结）

> 改动本文件中的任何字段，需要提 PR 并在群里公告，全组当天 rebase。

## 1. 消息

### Track.msg —— 一个被跟踪的匿名目标

| 字段 | 类型 | 说明 |
|---|---|---|
| id | uint32 | 匿名轨迹 ID，每晚从 1 开始 |
| x, y | float32 | map 坐标系，m |
| vx, vy | float32 | m/s |
| speed | float32 | 标量速度 |
| heading | float32 | rad，逆时针为正 |
| room | string | 归属房间号，未归属为 `""` |

### BehaviorState.msg

| 字段 | 类型 | 说明 |
|---|---|---|
| track_id | uint32 | |
| level | uint8 | 0 正常 / 1 关注 / 2 警告 / 3 紧急 |
| room | string | |
| zone | string | 当前区域名 |
| reversals | uint16 | 折返次数 |
| duration | float32 | 已观察时长，s |
| exit_dwell | float32 | 出口区累计停留，s |
| flags | uint8 | bit0 未归属 / bit1 基线缺失 |

### BehaviorEvent.msg

| 字段 | 类型 | 说明 |
|---|---|---|
| event_id | string | uuid，用于去重 |
| level | uint8 | |
| type | string | wander / exit / cross_line / still |
| track_id | uint32 | |
| room | string | |
| reversals | uint16 | |
| duration | float32 | |
| message | string | 直接推送的一句话 |

## 2. 话题

| 话题 | 类型 | 发布者 | 订阅者 | 频率 | QoS |
|---|---|---|---|---|---|
| `/scan` | LaserScan | 车 | 感知 | 10 Hz | **BestEffort** |
| `/tracks` | TrackArray | 感知 | 判定 / 巡查 / UI | 10 Hz | Reliable |
| `/behavior_state` | BehaviorStateArray | 判定 | UI | 5 Hz | Reliable |
| `/events` | BehaviorEvent | 判定 | UI | 事件 | Reliable |
| `/cmd_vel` | Twist | Nav2（controller_server；巡查通过 FollowWaypoints 动作驱动） | 车 | 10 Hz | — |
| `/ui/command` | String | UI | 巡查 | 事件 | Reliable |

> `/scan` 订阅必须使用 `rclpy.qos.qos_profile_sensor_data`。

## 3. 配置文件

### zones.yaml（P1 维护）

```yaml
zones:            # 区域多边形
  - {name: corridor, type: corridor, polygon: [[x,y], ...]}
  - {name: exit_fire, type: exit, polygon: [...]}
  - {name: rest_area, type: rest, polygon: [...]}
rooms:            # 房间：只需要门点和朝向
  - {id: "302", door: [4.2, 0.5], yaw: 1.5708}
door_lines:       # 门线：穿越即 L3
  - {name: fire_door, p1: [22.9, 0.0], p2: [22.9, 1.0]}
```

### rules.yaml（P3 维护）

```yaml
rules:
  L1: {reversals: 2}
  L2: {reversals: 5, exit_dwell: 20.0, still_corridor: 180.0}
  L3: {exit_dwell: 60.0}
```

## 4. 数据库（SQLite）

```sql
CREATE TABLE tracks(night TEXT, track_id INT, room TEXT, t REAL, x REAL, y REAL);
CREATE TABLE events(event_id TEXT PRIMARY KEY, night TEXT, level INT, type TEXT,
                    room TEXT, t REAL, reversals INT, duration REAL, message TEXT,
                    ack TEXT);
CREATE TABLE room_baseline(room TEXT, night TEXT, max_reversals INT,
                           PRIMARY KEY(room, night));
```

- `ack`：`normal` / `false_alarm`，未确认为 `NULL`
- `night` 边界按 Asia/Shanghai 计算（可用 `NIGHTWATCH_TZ` 覆盖，避免虚拟机 UTC 导致夜班偏移）
- `room_baseline` 每夜每房间一行，记录该夜最大折返数；未出现的夜不写行

## 5. HTTP / WebSocket

### 5.1 通用约定

| 项 | 约定 |
|---|---|
| `night` | 夜班标签，取**当班开始日**：`2026-12-16` 表示 12-16 20:00 至 12-17 06:00，跨午夜算同一夜 |
| `t` | Unix epoch 秒（float），全部接口同一基准；events 的 `t` 为事件触发时刻 |
| 排序 | `/nights` 按 night 倒序；`/tracks`、`/events` 按 t 升序；`/rooms` 按 room 升序 |
| 空数据 | 合法的 night 但无数据时返回 `[]`，不返回 404 |
| `room` | 未归属为 `""` |

### 5.2 接口

**WS `/ws`**（5 Hz 推送）

```json
{"t":"23:47:12","tracks":[...],"states":[...],"events":[...],"patrol":{},"online":true}
```

**GET `/api/nights`**

```json
[{"night":"2026-12-16","events":3,"max_level":3}]
```

**GET `/api/night/{night}/tracks`**

```json
[{"track_id":1,"t":1765900000.5,"x":4.2,"y":0.5,"room":"302"}]
```

**GET `/api/night/{night}/events`**

```json
[{"event_id":"7f3c...","level":2,"type":"wander","room":"302",
  "t":1765900000.5,"reversals":11,"duration":760.0,
  "message":"L2 302 折返11次 已观察760秒"}]
```

**GET `/api/rooms`**

```json
[{"room":"302","last_night_reversals":11,"baseline":2.0,"nights":5,
  "baseline_ready":true,"pending":false}]
```

| 字段 | 含义 |
|---|---|
| `last_night_reversals` | 最近一夜该房间最大折返数，无数据为 0 |
| `baseline` | 最近最多 7 夜的中位数；未就绪时为 `null` |
| `nights` | 参与基线的夜数 |
| `baseline_ready` | `nights >= 3` |
| `pending` | 该房间最近一夜存在 level ≥ 2 且未 ack 的事件 |

`room=""` 的条目排在最后，汇总未归属轨迹；其 `baseline` 为 `null`、`baseline_ready` 为 `false`。

**POST `/api/events/{event_id}/ack`**

```json
请求 {"label": "normal" | "false_alarm"}   # 可省略请求体，省略时记为 normal
返回 {"ok": true}
```

重复 ack 幂等，仍返回 `{"ok": true}`。

**GET `/api/health`**

```json
{"ok": true, "age": 0.3}
```

### 5.3 后端环境变量

| 变量 | 默认 | 说明 |
|---|---|---|
| `NIGHTWATCH_DB` | `nightwatch.db` | SQLite 文件路径（相对当前工作目录） |
| `NIGHTWATCH_WEBHOOK` | 空（禁用） | 飞书 / 企业微信群机器人地址；L2/L3 事件自动推送 |
| `NIGHTWATCH_TZ` | `Asia/Shanghai` | 夜班边界的时区 |

## 6. 全局约定

| 项 | 约定 |
|---|---|
| 单位 | SI：m / s / rad |
| 坐标系 | `map → odom → base_footprint → laser_link` |
| 时间 | 一律 `header.stamp` |
| 角度 | 逆时针为正 |
| 环境变量 | `export ROS_DOMAIN_ID=42` |

## 7. 变更记录

| 日期 | 改了什么 | 影响 |
|---|---|---|
| 2026-12-14 | 初始版本 v1.0 | — |
| 2026-12-17 | 明确 HTTP JSON 字段与 `night`/`t` 语义（P0 与 P4 确认） | P0 按此实现 `server.py`，P4 按此对接 |
| 2026-12-17 | P0 实现后端：events 增加 `ack` 列；新增 `NIGHTWATCH_DB` / `NIGHTWATCH_WEBHOOK` / `NIGHTWATCH_TZ` 环境变量 | 无破坏性变更 |
| 2026-12-22 | P1 实现巡查与真车 Nav2 启动：`/cmd_vel` 由 Nav2 发布；巡查改为 Cancel/Resume Nav2 航点，不再直接发速度；新增 `robot_state_publisher` + `odom2tf` + Nav2（AMCL/map_server）启动 | `/cmd_vel` 发布者变化，话题/字段不变；perception 依赖的 `map` TF 由 Nav2 AMCL 提供 |
| 2026-12-23 | 折返等级默认阈值调整：L1 5→2 次、L2 10→5 次（`rules.yaml`） | 同为 2 次折返时提前到 L1、5 次到 L2；事件字段/接口不变 |
