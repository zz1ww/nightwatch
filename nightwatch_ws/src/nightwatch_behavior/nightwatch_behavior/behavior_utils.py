# 判定节点的纯函数工具（不依赖 ROS，Windows 可单测）
# 职责：时间戳解析、dt 保护、静止判断、事件类型与 30 分钟去重

import math


EVENT_TYPE_BY_REASON = {
    'cross_line': 'cross_line',
    'exit_dwell': 'exit',
    'reversals': 'wander',
    'still': 'still',
}


def finite_float(value):
    """转成有限浮点数；非法/NaN/inf 返回 None。"""
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def stamp_to_sec(sec, nanosec):
    """把 ROS Header.stamp 的 sec/nanosec 转成秒；0/负数/非法返回 None。"""
    sec_v = finite_float(sec)
    ns_v = finite_float(nanosec)
    if sec_v is None or ns_v is None:
        return None
    if sec_v < 0.0 or ns_v < 0.0:
        return None
    total = sec_v + ns_v / 1e9
    if not math.isfinite(total) or total <= 0.0:
        return None
    return total


def clamp_dt(prev_sec, cur_sec, max_dt):
    """按 header.stamp 计算本次 dt；非法/倒退返回 0，过大值截断到 max_dt。"""
    prev_v = finite_float(prev_sec)
    cur_v = finite_float(cur_sec)
    if prev_v is None or cur_v is None:
        return 0.0
    raw = cur_v - prev_v
    if not math.isfinite(raw) or raw <= 0.0:
        return 0.0
    limit = finite_float(max_dt)
    if limit is None or limit < 0.0:
        limit = 0.0
    return min(raw, limit)


def is_still_speed(speed, threshold):
    """低速静止判断；NaN/负数速度按“不静止”兜底。"""
    speed_v = finite_float(speed)
    threshold_v = finite_float(threshold)
    if speed_v is None or threshold_v is None:
        return False
    return 0.0 <= speed_v < threshold_v


def event_type_for(reason):
    """把 level_of 的 reason 映射为 /events 的 type。"""
    return EVENT_TYPE_BY_REASON.get(reason, 'wander')


def should_emit_event(event_window, key, now_sec, window_sec):
    """判断并记录事件去重窗口；窗口内同 key 返回 False。

    event_window: 可变字典 key -> 上次触发时间（秒）
    key: 建议 (track_id, type, level)
    非法 now/window 时 fail-open，不记录，避免异常输入吞掉事件。
    """
    now_v = finite_float(now_sec)
    window_v = finite_float(window_sec)
    if now_v is None or window_v is None:
        return True
    window_v = max(0.0, window_v)

    last_v = None
    if event_window is not None:
        last = event_window.get(key)
        if last is not None:
            last_v = finite_float(last)
    if last_v is not None and 0.0 <= now_v - last_v < window_v:
        return False
    if event_window is not None:
        event_window[key] = now_v
    return True
