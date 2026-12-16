# 规则引擎（负责人：P3）
# 纯函数，方便单元测试：输入特征，输出等级
#
# 等级定义：
#   L0 正常 / L1 关注 / L2 警告 / L3 紧急

import math
from collections import deque


def _param_float(params, key, default):
    try:
        value = float(params.get(key, default))
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def level_of(reversals, exit_dwell, still_time, in_rest, crossed, cfg):
    """返回 (level, reason)

    cfg 结构见 config/rules.yaml，例如：
      L1: {reversals: 5}
      L2: {reversals: 10, exit_dwell: 20, still_corridor: 180}
      L3: {exit_dwell: 60}
    """
    if crossed:
        return 3, 'cross_line'
    if exit_dwell >= cfg['L3']['exit_dwell']:
        return 3, 'exit_dwell'
    if exit_dwell >= cfg['L2']['exit_dwell']:
        return 2, 'exit_dwell'
    if reversals >= cfg['L2']['reversals']:
        return 2, 'reversals'
    if reversals >= cfg['L1']['reversals']:
        return 1, 'reversals'
    if (not in_rest) and still_time >= cfg['L2']['still_corridor']:
        return 2, 'still'
    return 0, 'normal'


class ReversalCounter:
    """每条轨迹一个实例，按时间顺序喂入 (t, s)，增量统计折返次数。

    口径：1 次折返 = 1 次方向反转；轨迹起点视为第 1 个极值点，
    之后每确认一个反向极值，count 加 1（即确认极值数 - 1）。

    参数来自 rules.yaml 的 params：
      corridor_filter_window  一维坐标的滑动平均窗（秒）
      reversal_min_amp        相邻极值的最小幅度差（米）
      reversal_min_gap        相邻确认极值的最小时间间隔（秒）
    """

    def __init__(self, params=None):
        params = params or {}
        self.filter_window = max(
            0.0, _param_float(params, 'corridor_filter_window',
                              _param_float(params, 'filter_window', 2.0)))
        self.min_amp = max(
            1e-6, _param_float(params, 'reversal_min_amp', 1.0))
        self.min_gap = max(
            0.0, _param_float(params, 'reversal_min_gap', 3.0))

        self._window = deque()       # 滤波窗口内的原始 (t, s)
        self._last_t = None
        self._last_ext_t = None      # 最近一次确认极值的时刻
        self._last_ext_s = None      # 最近一次确认极值的 s
        self._direction = 0          # +1 上行，-1 下行，0 尚未确定方向
        self._cand_t = None          # 当前方向的候选极值
        self._cand_s = None
        self._count = 0

    @property
    def count(self):
        return self._count

    def add(self, t, s):
        """喂入一个采样点；时间非单调/非有限值时忽略，避免污染状态。"""
        try:
            t, s = float(t), float(s)
        except (TypeError, ValueError):
            return
        if not (math.isfinite(t) and math.isfinite(s)):
            return
        if self._last_t is not None and t <= self._last_t:
            return
        self._last_t = t

        self._window.append((t, s))
        cutoff = t - self.filter_window
        while self._window and self._window[0][0] < cutoff:
            self._window.popleft()
        filtered = sum(v for _, v in self._window) / len(self._window)
        self._update(t, filtered)

    def _update(self, t, s):
        if self._last_ext_t is None:
            self._last_ext_t, self._last_ext_s = t, s
            return

        if self._direction == 0:
            if s - self._last_ext_s >= self.min_amp:
                self._direction = 1
                self._cand_t, self._cand_s = t, s
            elif self._last_ext_s - s >= self.min_amp:
                self._direction = -1
                self._cand_t, self._cand_s = t, s
            return

        if self._direction == 1:
            if s > self._cand_s:
                self._cand_t, self._cand_s = t, s
            elif self._cand_s - s >= self.min_amp:
                self._maybe_confirm(t, s, new_direction=-1)
        else:
            if s < self._cand_s:
                self._cand_t, self._cand_s = t, s
            elif s - self._cand_s >= self.min_amp:
                self._maybe_confirm(t, s, new_direction=1)

    def _maybe_confirm(self, t, s, new_direction):
        # 幅度条件在进入方向后已满足；这里仍检查，便于异常参数兜底
        amplitude_ok = abs(self._cand_s - self._last_ext_s) >= self.min_amp
        gap_ok = (self._cand_t - self._last_ext_t) >= (self.min_gap - _EPS)
        if amplitude_ok and gap_ok:
            self._count += 1

        # 无论是否计数，都把候选极值作为新的参考并切换方向。
        # 间隔不足时这是在“合并”一次过快的抖动，同时避免状态卡死。
        self._last_ext_t, self._last_ext_s = self._cand_t, self._cand_s
        self._direction = new_direction
        self._cand_t, self._cand_s = t, s


_EPS = 1e-9


def count_reversals(samples, params=None):
    """离线折返计数入口。

    samples 推荐为 [(t, s), ...]（t 秒，s 为投影后的一维坐标）。
    为兼容旧接口，也接受纯 s 序列并按 /tracks 的 10 Hz 估计时间。
    """
    counter = ReversalCounter(params)
    for index, sample in enumerate(samples):
        if isinstance(sample, (tuple, list)) and len(sample) >= 2:
            t, s = sample[0], sample[1]
        else:
            t, s = index * 0.1, sample
        counter.add(t, s)
    return counter.count
