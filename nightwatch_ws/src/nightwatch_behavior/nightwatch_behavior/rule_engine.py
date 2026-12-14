# 规则引擎（负责人：P3）
# 纯函数，方便单元测试：输入特征，输出等级
#
# 等级定义：
#   L0 正常 / L1 关注 / L2 警告 / L3 紧急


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


def count_reversals(s_values):
    """TODO(P3-4)：一维折返计数

    输入：轨迹点投影到走廊中线后的一维坐标序列 s(t)
    输出：折返次数（方向反转次数）

    参考做法：
      1. 对 s(t) 做 2 s 低通滤波
      2. 找局部极值（相邻极值必须交替出现）
      3. 施加三重约束：幅度 > min_amp(1.0 m)、间隔 > min_gap(3 s)、极值交替
      4. 极值个数 - 1 = 折返次数
    """
    return 0
