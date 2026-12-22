#!/usr/bin/env python3
# 区域校验（负责人：P6 / P1）
# 检查 zones.yaml：区域多边形、房间号重复、门点是否在走廊内、门间距、
# exit/rest 区域是否互相重叠、门线是否有效。
#
# 用法：
#   ros2 run nightwatch_tools check_zones
#   ros2 run nightwatch_tools check_zones --zones /path/to/zones.yaml
# 返回码：0 通过，1 有错误。

import argparse
import math
import os
import sys

import yaml

_EPS = 1e-9


def _valid_point(point):
    try:
        x, y = float(point[0]), float(point[1])
    except (TypeError, ValueError, IndexError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return x, y


def _point_in_poly(x, y, poly):
    """射线法（边界算在内部），与 behavior/zone_manager 的规则一致。"""
    if not poly or len(poly) < 3:
        return False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if abs((x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)) <= _EPS:
            if (min(x1, x2) - _EPS <= x <= max(x1, x2) + _EPS and
                    min(y1, y2) - _EPS <= y <= max(y1, y2) + _EPS):
                return True
    inside = False
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < xin:
                inside = not inside
    return inside


def _point_strictly_in_poly(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < xin:
                inside = not inside
    return inside


def _orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_cross(a, b, c, d):
    """严格相交（端点/共线不算）。"""
    o1 = _orient(a, b, c)
    o2 = _orient(a, b, d)
    o3 = _orient(c, d, a)
    o4 = _orient(c, d, b)
    if abs(o1) <= _EPS or abs(o2) <= _EPS or abs(o3) <= _EPS or abs(o4) <= _EPS:
        return False
    return (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0)


def _polys_overlap(poly_a, poly_b):
    for i in range(len(poly_a)):
        p1, p2 = poly_a[i], poly_a[(i + 1) % len(poly_a)]
        for j in range(len(poly_b)):
            q1, q2 = poly_b[j], poly_b[(j + 1) % len(poly_b)]
            if _segments_cross(p1, p2, q1, q2):
                return True
    for p in poly_a:
        if _point_strictly_in_poly(p[0], p[1], poly_b):
            return True
    for q in poly_b:
        if _point_strictly_in_poly(q[0], q[1], poly_a):
            return True
    return False


def _polygon_area(poly):
    s = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return abs(s) / 2.0


def check_zones(data, min_door_dist=0.5):
    """返回 (errors, warnings)，都不为 None。"""
    errors = []
    warnings = []
    if not isinstance(data, dict):
        return ['zones.yaml 顶层不是映射（应为 zones/rooms/door_lines）'], warnings

    zones = data.get('zones') or []
    rooms = data.get('rooms') or []
    door_lines = data.get('door_lines') or []
    if not isinstance(zones, list):
        errors.append('zones 必须是列表')
        zones = []
    if not isinstance(rooms, list):
        errors.append('rooms 必须是列表')
        rooms = []
    if not isinstance(door_lines, list):
        errors.append('door_lines 必须是列表')
        door_lines = []

    names = set()
    corridors = []
    solid = []
    for i, z in enumerate(zones):
        if not isinstance(z, dict):
            errors.append('zones[%d] 不是映射' % i)
            continue
        name = str(z.get('name', '')).strip()
        ztype = str(z.get('type', '')).strip()
        if not name:
            errors.append('zones[%d] 缺少 name' % i)
        elif name in names:
            errors.append('区域名重复: %s' % name)
        names.add(name)
        if ztype not in ('corridor', 'exit', 'rest'):
            warnings.append('区域 %s 的类型未知: %r' % (name, ztype))
        raw = z.get('polygon') or []
        pts = []
        bad = False
        for p in raw:
            q = _valid_point(p)
            if q is None:
                bad = True
            else:
                pts.append(q)
        if bad or len(pts) < 3:
            errors.append('区域 %s 的 polygon 无效（至少 3 个有限数值点）' % name)
            continue
        if _polygon_area(pts) < 0.01:
            errors.append('区域 %s 的 polygon 面积过小' % name)
            continue
        solid.append((name, ztype, pts))
        if ztype == 'corridor':
            corridors.append(pts)

    if not corridors:
        errors.append('缺少 corridor 区域（zone_manager 的一维投影依赖它）')

    # exit / rest 之间不允许重叠（corridor 与它们有意嵌套，不检查）
    for i in range(len(solid)):
        for j in range(i + 1, len(solid)):
            n1, t1, p1 = solid[i]
            n2, t2, p2 = solid[j]
            if t1 == 'corridor' or t2 == 'corridor':
                continue
            if _polys_overlap(p1, p2):
                errors.append('区域 %s(%s) 与 %s(%s) 重叠' % (n1, t1, n2, t2))

    ids = set()
    doors = []
    for i, r in enumerate(rooms):
        if not isinstance(r, dict):
            errors.append('rooms[%d] 不是映射' % i)
            continue
        rid = str(r.get('id', '')).strip()
        if not rid:
            errors.append('rooms[%d] 缺少 id' % i)
        elif rid in ids:
            errors.append('房间号重复: %s' % rid)
        ids.add(rid)
        door = _valid_point(r.get('door', ()))
        if door is None:
            errors.append('房间 %s 的 door 无效' % rid)
            continue
        doors.append((rid, door))
        if corridors and not any(
                _point_in_poly(door[0], door[1], poly) for poly in corridors):
            errors.append('房间 %s 的门 (%.2f, %.2f) 不在 corridor 区域内' % (
                rid, door[0], door[1]))

    for i in range(len(doors)):
        for j in range(i + 1, len(doors)):
            rid1, d1 = doors[i]
            rid2, d2 = doors[j]
            dist = math.hypot(d1[0] - d2[0], d1[1] - d2[1])
            if dist < min_door_dist - _EPS:
                errors.append('房间 %s 与 %s 的门间距 %.2f m 过小（< %.2f m）' % (
                    rid1, rid2, dist, min_door_dist))

    for i, line in enumerate(door_lines):
        if not isinstance(line, dict):
            errors.append('door_lines[%d] 不是映射' % i)
            continue
        p1 = _valid_point(line.get('p1', ()))
        p2 = _valid_point(line.get('p2', ()))
        if p1 is None or p2 is None:
            errors.append('door_lines[%d] 的 p1/p2 无效' % i)
            continue
        if math.hypot(p2[0] - p1[0], p2[1] - p1[1]) < 0.1:
            errors.append('door_lines[%d] 长度过短' % i)

    if not rooms and not errors:
        warnings.append('没有配置任何房间（rooms 为空）')

    return errors, warnings


def _default_zones_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(
            get_package_share_directory('nightwatch_bringup'), 'config', 'zones.yaml')
    except Exception:
        from pathlib import Path
        return str(Path(__file__).resolve().parents[2] /
                   'nightwatch_bringup' / 'config' / 'zones.yaml')


def main(argv=None):
    parser = argparse.ArgumentParser(description='校验 zones.yaml')
    parser.add_argument('--zones', default=None, help='zones.yaml 路径')
    parser.add_argument('--min-door-dist', type=float, default=0.5,
                        help='相邻房门最小间距（米）')
    args = parser.parse_args(argv if argv is not None else sys.argv[1:])

    path = args.zones or _default_zones_path()
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except Exception as exc:
        print('无法读取 %s: %s' % (path, exc))
        return 1

    errors, warnings = check_zones(data, args.min_door_dist)
    for w in warnings:
        print('警告: %s' % w)
    for e in errors:
        print('错误: %s' % e)
    if errors:
        print('校验失败：%d 个错误，%d 个警告（%s）' % (
            len(errors), len(warnings), path))
        return 1
    print('校验通过：zones=%d rooms=%d door_lines=%d（%s）' % (
        len(data.get('zones') or []), len(data.get('rooms') or []),
        len(data.get('door_lines') or []), path))
    return 0


if __name__ == '__main__':
    sys.exit(main())
