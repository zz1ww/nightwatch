# 区域管理（负责人：P3）
# 职责：点在多边形、区域优先级、最近房门归属、门线穿越
# 数据来自 nightwatch_bringup/config/zones.yaml；本模块为纯 Python，不依赖 ROS

import math


_EPS = 1e-9
# 区域类型优先级：出口优先于休息区，休息区优先于走廊
_ZONE_PRIORITY = {'exit': 0, 'rest': 1, 'corridor': 2}


def _valid_point(point):
    """把 (x, y) 转成有限浮点二元组；非法时返回 None。"""
    try:
        x, y = float(point[0]), float(point[1])
    except (TypeError, ValueError, IndexError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return x, y


def _sign(value):
    if value > _EPS:
        return 1
    if value < -_EPS:
        return -1
    return 0


def _cross(ax, ay, bx, by):
    return ax * by - ay * bx


def _point_on_segment(x, y, x1, y1, x2, y2):
    """点是否在线段上（含端点），用于让边界点也属于区域。"""
    dx, dy = x2 - x1, y2 - y1
    if abs(_cross(dx, dy, x - x1, y - y1)) > _EPS:
        return False
    return (min(x1, x2) - _EPS <= x <= max(x1, x2) + _EPS and
            min(y1, y2) - _EPS <= y <= max(y1, y2) + _EPS)


def _proper_intersection(a, b, c, d):
    """线段 a-b 与 c-d 是否“严格相交”（端点/共线不算）。"""
    abx, aby = b[0] - a[0], b[1] - a[1]
    cdx, cdy = d[0] - c[0], d[1] - c[1]
    c1 = _sign(_cross(abx, aby, c[0] - a[0], c[1] - a[1]))
    c2 = _sign(_cross(abx, aby, d[0] - a[0], d[1] - a[1]))
    c3 = _sign(_cross(cdx, cdy, a[0] - c[0], a[1] - c[1]))
    c4 = _sign(_cross(cdx, cdy, b[0] - c[0], b[1] - c[1]))
    if c1 == 0 or c2 == 0 or c3 == 0 or c4 == 0:
        # 点正好落在门线上时，本帧不判定，等下一帧明确在某一侧
        return False
    return c1 != c2 and c3 != c4


def point_in_poly(x, y, poly):
    """射线法判断点是否在多边形内，poly = [[x, y], ...]；边界算在内部。"""
    if not poly or len(poly) < 3:
        return False

    # 边界点单独处理，保证区域边界上的点也有确定归属
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if _point_on_segment(x, y, x1, y1, x2, y2):
            return True

    inside = False
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1
            if x < xin:
                inside = not inside
    return inside


class ZoneManager:

    def __init__(self, zones, room_max_dist=5.0):
        zones = zones or {}
        self.zones = list(zones.get('zones', []) or [])
        self.rooms = list(zones.get('rooms', []) or [])
        self.door_lines = list(zones.get('door_lines', []) or [])
        try:
            room_max_dist = float(room_max_dist)
        except (TypeError, ValueError):
            room_max_dist = 5.0
        self.room_max_dist = max(0.0, room_max_dist)

        self._type_by_name = {}
        for z in self.zones:
            name = z.get('name', '')
            if name:
                self._type_by_name[name] = z.get('type', '')

        # 同类区域保持 yaml 顺序（sort 是稳定的）；类型未知的放最后
        self._ordered_zones = sorted(
            self.zones,
            key=lambda z: _ZONE_PRIORITY.get(z.get('type', ''), 3))
        self._projection = self._corridor_projection()

    def _corridor_projection(self):
        """取 corridor 最长边的方向作为一维投影轴；无 corridor 时退回 x 轴。"""
        for z in self.zones:
            if z.get('type') != 'corridor':
                continue
            poly = z.get('polygon') or []
            if len(poly) < 2:
                continue
            best_len = -1.0
            best = None
            n = len(poly)
            for i in range(n):
                p1 = _valid_point(poly[i])
                p2 = _valid_point(poly[(i + 1) % n])
                if p1 is None or p2 is None:
                    continue
                dx, dy = p2[0] - p1[0], p2[1] - p1[1]
                length = math.hypot(dx, dy)
                if length > best_len and length > _EPS:
                    best_len = length
                    best = (p1[0], p1[1], dx / length, dy / length)
            if best is not None:
                return best
        return (0.0, 0.0, 1.0, 0.0)

    def project_s(self, x, y):
        """把二维点投影到走廊方向的一维坐标 s(t)。"""
        ox, oy, ux, uy = self._projection
        return (x - ox) * ux + (y - oy) * uy

    def zone_type(self, zone_name):
        return self._type_by_name.get(zone_name, '')

    # P3-1：返回点所在区域名；不在任何区域返回 ''
    def zone_of(self, x, y):
        for z in self._ordered_zones:
            poly = z.get('polygon') or []
            if point_in_poly(x, y, poly):
                return z.get('name', '')
        return ''

    # P3-2：最近房门归属；距离超过 room_max_dist 返回 ''
    def room_of(self, x, y):
        best, best_d = '', 1e9
        for r in self.rooms:
            door = _valid_point(r.get('door', ()))
            if door is None:
                continue
            d = math.hypot(x - door[0], y - door[1])
            if d < best_d:
                best, best_d = r.get('id', ''), d
        return best if best_d <= self.room_max_dist else ''

    # P3-3：前后两帧是否跨越门线（严格相交，门线延长线上的跨越不算）
    def crossed_line(self, p_prev, p_cur):
        prev = _valid_point(p_prev) if p_prev is not None else None
        cur = _valid_point(p_cur) if p_cur is not None else None
        if prev is None or cur is None:
            return False
        for line in self.door_lines:
            p1 = _valid_point(line.get('p1', ()))
            p2 = _valid_point(line.get('p2', ()))
            if p1 is None or p2 is None:
                continue
            if _proper_intersection(prev, cur, p1, p2):
                return True
        return False
