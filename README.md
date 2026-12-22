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
                                       │  [nightwatch_patrol] ──FollowWaypoints──► Nav2 ──/cmd_vel──► 车 │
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
# 0. 依赖（没装过再装）
sudo apt install ros-humble-nav2-bringup ros-humble-robot-state-publisher \
                 ros-humble-nav2-map-server

# 1. 先确认 micro-ROS Agent 已启动、/scan 与 /odom 有频率
ros2 topic hz /scan
ros2 topic hz /odom

# 2. 建图后把 fishbot_map.yaml / .pgm 放进 nightwatch_bringup/maps/，
#    或启动时用绝对路径指定：
ros2 launch nightwatch_bringup bringup_real.launch.py map:=$HOME/maps/fishbot_map.yaml
```

`bringup_real` 会一起拉起：

| 启动的节点 | 作用 |
|---|---|
| `robot_state_publisher` + `odom2tf` | 发布 `base_footprint -> base_link -> laser_link`、`odom -> base_footprint` TF |
| Nav2（`nav2_bringup`） | map_server + AMCL + 规划/控制/行为，`/cmd_vel` 由它发布 |
| `nightwatch_perception` / `behavior` / `patrol` / `ui` | 夜巡业务链路 |

巡查航点在 `nightwatch_patrol/config/patrol.yaml` 的 `waypoints_x/y/yaw` 里按真实地图填写
（改完重新 `colcon build --symlink-install` 或直接改安装目录下的副本）。

> 节点只依赖话题，所以**把整个 workspace 拷到上位机，编译后 `ros2 launch` 就行**，不需要改任何代码。
> Agent 与雷达驱动不归 `bringup_real` 管，需要单独启动。

### 4.5 标注房间与校验区域

```bash
# 1. 在 RViz 用 Publish Point 点门的位置（同时运行下面的命令）
#    建议直接指定源文件，避免写到 install/ 目录
ros2 run nightwatch_tools label_room 302 \
  --zones ~/nightwatch/nightwatch_ws/src/nightwatch_bringup/config/zones.yaml

# 2. 校验：区域多边形、门点是否在走廊、门间距、exit/rest 是否重叠
ros2 run nightwatch_tools check_zones \
  --zones ~/nightwatch/nightwatch_ws/src/nightwatch_bringup/config/zones.yaml
```

> `label_room` 会保留 `zones.yaml` 的其余内容与注释，只增改 `rooms` 里的那一行；
> 校验通过后再重新 `colcon build --symlink-install`（或用 `--zones` 确认路径）。
> `nightwatch_ui/web/index.html` 里的 `ZONES` 仍是固定坐标，**按真实地图改完
> `zones.yaml` 后要同步改前端**，否则页面画出的位置和真实不符。

### 4.6 里程计标定

`/odom` 由主控板按编码器积分得到，在配置助手（FishBot 二驱主控板）里可改：

| 配置项 | 默认 | 影响 |
|---|---|---|
| `wheel_diameter` | 65（mm） | 直线距离比例，越大 odom 走得越远 |
| `pulse_ration` / `reducate_ration` | 44 / 40.5 | 每脉冲距离，作用同轮径 |
| `wheel_distance` | 172.75（mm） | 转向角度，越小同样差速下转得越快 |
| `odom_pub_period` | 50（ms） | odom 周期（20 Hz） |

标定步骤（验收：直行 5 m 误差 < 20 cm）：

1. 地面量 5 m，两端贴胶带；车放在起点、车头对齐，记录 `/odom` 的初始 x/y；
2. 让车直行到终点，读出 `/odom` 位移 d_odom；
3. 若偏差 > 0.2 m，按比例改 `wheel_diameter`：`new = old × 5 / d_odom`；
4. 原地转 360°，比较 odom yaw 变化与实际转角，按比例改 `wheel_distance`：
   `new = old × Δyaw_odom / Δyaw_real`；
5. 配置助手写入并重启，复测。

> 初始定位：AMCL 默认以地图原点 (0,0,0) 作为初始位姿
> （`nav2_params.yaml` 的 `amcl.initial_pose`）。车放在建图起点附近、朝向大致一致时，
> 行走到有特征的地方后激光会自动纠正；偏差较大就在启动时加 `rviz:=true`，
> 用 RViz 的 2D Pose Estimate 指一下（或发布 `/initialpose`）。

---

## 5. 模块与负责人

| 模块 | 负责人 | 输入 | 输出 |
|---|---|---|---|
| `nightwatch_perception` | P2 感知 | `/scan` | `/tracks` |
| `nightwatch_behavior` | P3 判定 | `/tracks` + 配置 | `/behavior_state` `/events` |
| `nightwatch_patrol` | P1 车长 | Nav2 + `/tracks` + `/behavior_state` | Nav2 `FollowWaypoints`（`/cmd_vel` 由 Nav2 发） |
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
| `/cmd_vel` | `geometry_msgs/Twist` | 10 Hz（Nav2 发布） |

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
