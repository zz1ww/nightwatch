# 夜巡 NightRound

> 一台夜间在养老院走廊巡查的小车：看见「腿」，连成「轨迹」，翻译成「行为」，该提醒的时候分级提醒。
>
> 整夜 90% 的走廊活动都是正常的起夜如厕，它只负责挑出那 1 次。

---

## 1. 这是什么

《夜巡》是一个基于 2D 激光雷达的夜间徘徊感知与预警系统。它用一台差速移动小车在养老机构走廊内定时巡查，
发现人体目标后**停住观察**（不跟随、不靠近），把运动连成匿名轨迹，用「折返次数 + 出口停留 + 静止」等可解释特征
判定徘徊行为，按 L0～L3 四级向护理员推送提醒。

**它不认识任何人，也不产生任何图像。**

- 全流程零图像，只有距离点与匿名轨迹 ID
- 以「房间」作为统计单元（单人间内住一位老人），用于建立个体基线
- 报警只报「位置 + 行为 + 时长」，由护理员到场确认是谁

---

## 2. 系统架构

```
        车上 ESP32 ──WiFi/UDP──┐
        雷达转接板 ──WiFi/TCP──┤      ┌──────────── 上位机 Ubuntu 22.04 ────────────┐
                                └─────►│ micro-ROS Agent :8888                      │
                                       │                                            │
   /scan ─────────────────────────────►│  [nightwatch_perception]                   │
                                       │        │ /tracks  10Hz                     │
                                       │        ▼                                   │
                                       │  [nightwatch_behavior]                     │
                                       │        │ /behavior_state 5Hz  /events       │
                                       │        ▼                                   │
                                       │  [nightwatch_ui] ──► 浏览器 / 飞书推送      │
                                       │        ▲                                   │
                                       │        │ /ui/command                       │
                                       │  [nightwatch_patrol] ──/cmd_vel──► 车       │
                                       └────────────────────────────────────────────┘
```

**三条设计铁律**

1. 节点之间**只通过话题通信**，禁止跨包 import；
2. 阈值、区域、房间**全部来自 yaml**，代码里不写魔法数字；
3. `nightwatch_msgs` 是唯一共享包，**改动需组长批准**。

---

## 3. 目录结构

```
nightwatch/
├── README.md                  # 本文件：架构与使用说明
├── 任务书_v1.0.md              # 分工与规范（发组员看这个）
├── requirements.txt
├── docs/
│   ├── interfaces.md          # 完整接口定义（消息/话题/配置/API）
│   └── 演示脚本.md             # 3 分钟演示怎么拍
└── nightwatch_ws/
    └── src/
        ├── nightwatch_msgs/       # 消息定义（共享，勿改）
        ├── nightwatch_perception/ # 感知：/scan -> /tracks
        ├── nightwatch_behavior/   # 判定：/tracks -> 等级与事件
        ├── nightwatch_patrol/     # 巡查：Nav2 航点 + 驻留观察
        ├── nightwatch_ui/         # 界面：FastAPI + WebSocket + 网页
        ├── nightwatch_bringup/    # 启动与配置（zones.yaml）
        └── nightwatch_tools/      # 假数据、标注、校验
```

---

## 4. 快速开始

### 4.1 环境要求

- Ubuntu 22.04 + ROS 2 Humble
- Python 3.10
- 依赖：`pip install -r requirements.txt`

### 4.2 编译

```bash
cd ~/nightwatch/nightwatch_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 4.3 没有车？先跑假数据（**第一周就干这个**）

```bash
# 终端 1：模拟一个在走廊来回走的人
ros2 run nightwatch_tools fake_publisher

# 终端 2：判定节点
ros2 run nightwatch_behavior behavior_node

# 终端 3：界面
ros2 run nightwatch_ui server
# 浏览器打开 http://localhost:8000
```

或者一条命令：

```bash
ros2 launch nightwatch_bringup bringup_fake.launch.py
```

### 4.4 接真车

```bash
# 1. 先确认 micro-ROS Agent 已启动、/scan 与 /odom 有频率
ros2 topic hz /scan

# 2. 启动全链路
ros2 launch nightwatch_bringup bringup_real.launch.py
```

> 节点只依赖话题，所以**把整个 workspace 拷到上位机，编译后 `ros2 launch` 就行**，不需要改任何代码。

---

## 5. 模块与负责人

| 模块 | 负责人 | 输入 | 输出 |
|---|---|---|---|
| `nightwatch_perception` | P2 感知 | `/scan` | `/tracks` |
| `nightwatch_behavior` | P3 判定 | `/tracks` + 配置 | `/behavior_state` `/events` |
| `nightwatch_patrol` | P1 车长 | Nav2 + `/tracks` | `/cmd_vel` |
| `nightwatch_ui` | P0 + P4 | 全部话题 + 数据库 | 网页 / 推送 |
| `nightwatch_bringup` | P1 车长 | — | launch / 配置 |
| `nightwatch_tools` | P5 文档 | — | 假数据 / 标注 / 指标 |

---

## 6. 接口速查

| 话题 | 消息 | 频率 |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz（BestEffort） |
| `/tracks` | `nightwatch_msgs/TrackArray` | 10 Hz |
| `/behavior_state` | `nightwatch_msgs/BehaviorStateArray` | 5 Hz |
| `/events` | `nightwatch_msgs/BehaviorEvent` | 事件 |
| `/cmd_vel` | `geometry_msgs/Twist` | 10 Hz |

完整字段见 `docs/interfaces.md`。

---

## 7. 开发约定

- 分支：`feat/<模块>-<名字>`，`main` 只接受 PR
- 提交：`feat(perception): 增加腿部宽度过滤`
- 每周末合并一次，打 tag `w1`…`w6`
- **接口不改**；确需改动，先提 PR 并在群里公告

---

## 8. 常见问题

| 现象 | 原因 |
|---|---|
| `/scan` 收不到 | 订阅方 QoS 必须是 `qos_profile_sensor_data`（BestEffort） |
| 界面空白 | 后端没起，或 WebSocket 地址写错 |
| 车连不上 | 虚拟机网卡没设桥接 / `udpserver_ip` 配的不是当前电脑 IP |
| 话题串到别人机器 | 所有人统一 `export ROS_DOMAIN_ID=42` |

---

## 9. 后端配置（P0）

后端 `nightwatch_ui` 通过环境变量配置：

| 变量 | 默认 | 说明 |
|---|---|---|
| `NIGHTWATCH_DB` | `nightwatch.db` | SQLite 文件路径 |
| `NIGHTWATCH_WEBHOOK` | 空（禁用） | 飞书 / 企业微信群机器人地址，L2/L3 事件自动推送 |
| `NIGHTWATCH_TZ` | `Asia/Shanghai` | 夜班边界时区 |

```bash
# 启动后端（可单独起，也可用 bringup_fake / bringup_real）
export NIGHTWATCH_WEBHOOK='https://open.feishu.cn/open-apis/bot/v2/hook/xxxxxxxx'
ros2 run nightwatch_ui server
```

- 浏览器打开 `http://<上位机IP>:8000`
- 数据库文件在启动目录下（或用 `NIGHTWATCH_DB` 指定）
- 后端单测：`cd nightwatch_ws/src/nightwatch_ui && python3 -m unittest discover -s test`
