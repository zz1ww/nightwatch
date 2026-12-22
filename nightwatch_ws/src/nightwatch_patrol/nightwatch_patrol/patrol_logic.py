# 巡查状态机的纯逻辑（不依赖 ROS，便于单元测试）
# 负责人：P1 车长

import math

STATE_IDLE = 0      # Nav2 未就绪 / 没有航点，原地待机
STATE_PATROL = 1    # 沿航点循环巡查
STATE_OBSERVE = 2   # 发现目标，原地驻留观察
STATE_HOLD = 3      # 出现 L3 事件，原地驻守

STATE_NAMES = {
    STATE_IDLE: 'IDLE',
    STATE_PATROL: 'PATROL',
    STATE_OBSERVE: 'OBSERVE',
    STATE_HOLD: 'HOLD',
}


def waypoints_from_arrays(xs, ys, yaws):
    """把 x/y/yaw 三个数组打包成 [(x, y, yaw), ...]；长度不一致时按最短的截断。"""
    n = min(len(xs), len(ys), len(yaws))
    return [(float(xs[i]), float(ys[i]), float(yaws[i])) for i in range(n)]


def nearest_track_distance(robot_xy, tracks_xy):
    """机器人到最近一条轨迹的距离（米）。

    robot_xy 为 None（还没拿到 TF）或没有轨迹时返回 None。
    """
    if robot_xy is None or not tracks_xy:
        return None
    rx, ry = robot_xy
    return min(math.hypot(float(tx) - rx, float(ty) - ry)
               for tx, ty in tracks_xy)


def state_after(current, nav_ready, near_person, max_level,
                person_gone_for, l3_gone_for,
                observe_grace=3.0, hold_grace=2.0):
    """计算下一步状态。

    nav_ready       Nav2 动作服务器是否就绪
    near_person     observe_radius 内是否有目标
    max_level       /behavior_state 里的最大等级（0~3）
    person_gone_for 距上一次看到目标过去了多少秒
    l3_gone_for     距上一次出现 L3 过去了多少秒
    """
    if not nav_ready:
        return STATE_IDLE
    if max_level >= 3:
        return STATE_HOLD
    if current == STATE_HOLD and l3_gone_for < hold_grace:
        return STATE_HOLD
    if near_person:
        return STATE_OBSERVE
    if current == STATE_OBSERVE and person_gone_for < observe_grace:
        return STATE_OBSERVE
    return STATE_PATROL
