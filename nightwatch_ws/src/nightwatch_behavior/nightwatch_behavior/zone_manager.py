# 区域管理（负责人：P3）
# 职责：点在多边形、最近房门归属、门线穿越
# 数据来自 nightwatch_bringup/config/zones.yaml

import math


def point_in_poly(x, y, poly):
    """射线法判断点是否在多边形内，poly = [[x, y], ...]"""
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1
            if x < xin:
                inside = not inside
    return inside


class ZoneManager:

    def __init__(self, zones):
        self.zones = zones.get('zones', [])
        self.rooms = zones.get('rooms', [])
        self.door_lines = zones.get('door_lines', [])

    # TODO(P3-1)：返回点所在区域名；不在任何区域返回 ''
    def zone_of(self, x, y):
        for z in self.zones:
            if point_in_poly(x, y, z['polygon']):
                return z['name']
        return ''

    # TODO(P3-2)：最近房门归属；距离超过 5 m 返回 ''
    def room_of(self, x, y):
        best, best_d = '', 1e9
        for r in self.rooms:
            dx = x - r['door'][0]
            dy = y - r['door'][1]
            d = math.hypot(dx, dy)
            if d < best_d:
                best, best_d = r['id'], d
        return best if best_d <= 5.0 else ''

    # TODO(P3-3)：前后两帧是否跨越门线（叉积符号变化）
    def crossed_line(self, p_prev, p_cur):
        return False
