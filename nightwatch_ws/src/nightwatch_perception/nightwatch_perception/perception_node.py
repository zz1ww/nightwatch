#!/usr/bin/env python3
# 感知模块（负责人：P2）
# 职责：/scan -> /tracks
#
# 处理链：滤波 -> 断点分割 -> 聚类 -> 腿部判定 -> 双腿配对 -> 跟踪（卡尔曼 + 匈牙利）
# 注意：/scan 的 QoS 必须用 qos_profile_sensor_data（BestEffort），否则收不到数据。
# 坐标：聚类/配对在雷达系做（刚体变换不改变距离），跟踪前用 TF 转到 map 输出；
#       取不到采样时刻的 TF 时丢弃本帧，禁止把雷达坐标冒充 map。

import math
import os
import time

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from sensor_msgs.msg import LaserScan

from nightwatch_msgs.msg import Track, TrackArray

try:
    from scipy.optimize import linear_sum_assignment
    HAS_SCIPY = True
except Exception:
    HAS_SCIPY = False

try:
    from tf2_ros import Buffer, TransformException, TransformListener
    HAS_TF2 = True
except Exception:
    HAS_TF2 = False


def _F(dt):
    return np.array([[1.0, 0.0, dt, 0.0],
                     [0.0, 1.0, 0.0, dt],
                     [0.0, 0.0, 1.0, 0.0],
                     [0.0, 0.0, 0.0, 1.0]])


def _Q(dt, sigma_a):
    q = sigma_a * sigma_a
    dt2 = dt * dt
    dt3 = dt2 * dt
    dt4 = dt2 * dt2
    return q * np.array([[dt4 / 4.0, 0.0, dt3 / 2.0, 0.0],
                         [0.0, dt4 / 4.0, 0.0, dt3 / 2.0],
                         [dt3 / 2.0, 0.0, dt2, 0.0],
                         [0.0, dt3 / 2.0, 0.0, dt2]])


class _TrackState:
    """单条轨迹：状态 [x, y, vx, vy]，匀速模型。"""

    _H = np.array([[1.0, 0.0, 0.0, 0.0],
                   [0.0, 1.0, 0.0, 0.0]])

    def __init__(self, tid, det, stamp, cfg):
        self.id = int(tid)
        self.x = np.array([det[0], det[1], 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([cfg['init_pos_var'], cfg['init_pos_var'],
                          cfg['init_vel_var'], cfg['init_vel_var']])
        self.R = np.eye(2) * cfg['obs_noise'] ** 2
        self.hits = 1          # 累计命中
        self.consec = 1        # 连续命中（确认用）
        self.misses = 0        # 连续丢失
        self.confirmed = False  # 连续命中达到 confirm_hits 后置 True，之后不再因单帧漏检掉线
        self.last_time = stamp
        self.det_conf = float(det[2])
        self.kind = int(det[3])
        self.heading = 0.0
        self.leg_axis = None
        self.axis_time = None

    def predict(self, dt, sigma_a):
        F = _F(dt)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + _Q(dt, sigma_a)

    def innovation(self, z, r_extra=0.0):
        y = z - self.x[:2]
        S = self.P[:2, :2] + self.R + np.eye(2) * r_extra
        return y, S

    def update(self, z, r_extra=0.0):
        y, S = self.innovation(z, r_extra)
        K = self.P[:, :2] @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ self._H) @ self.P

    def confidence(self):
        return max(0.0, min(1.0, self.det_conf * self.hits / (self.hits + self.misses)))


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception_node')

        # ros2 run 与两个 launch 使用同一份默认参数，仍允许 ROS 参数覆盖。
        cfg = os.path.join(get_package_share_directory('nightwatch_perception'),
                           'config', 'params.yaml')
        with open(cfg, encoding='utf-8') as f:
            defaults = yaml.safe_load(f)['perception_node']['ros__parameters']
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        self._kf_cfg = {'init_pos_var': float(self.p['init_pos_var']),
                        'init_vel_var': float(self.p['init_vel_var']),
                        'obs_noise': float(self.p['obs_noise'])}

        # ---- 房间归属：读 P1 的 zones.yaml（与 P3 的 room_of 规则一致），失败则留空 ----
        self.rooms = []
        try:
            zpath = os.path.join(get_package_share_directory('nightwatch_bringup'),
                                 'config', 'zones.yaml')
            with open(zpath, encoding='utf-8') as f:
                self.rooms = list((yaml.safe_load(f) or {}).get('rooms') or [])
        except (LookupError, OSError, yaml.YAMLError) as exc:
            self.get_logger().warn('未加载 zones.yaml，room 将输出空串: %s' % exc)

        # ---- TF：map <- 雷达坐标系 ----
        self.tf_buffer = None
        self.tf_listener = None
        if HAS_TF2:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        else:
            self.get_logger().warn('tf2_ros 不可用，非输出坐标系的扫描将被丢弃')

        self.sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(TrackArray, '/tracks', 10)

        self.next_id = 1
        self.tracks = []          # 最新一帧要对外发布的 Track 消息列表
        self.track_states = []    # 内部卡尔曼轨迹
        self._angle_inc = 0.0
        self._cur_tf = None
        self._last_scan_wall = None
        self._last_stamp = None
        self._tf_warned = False
        # 正常输出由新扫描驱动。定时器只负责在断流时清除下游的旧目标。
        self.timer = self.create_timer(1.0 / self.p['publish_rate'], self.check_stale)

        self.get_logger().info('perception_node 已启动，等待 /scan ...')

    # ---------------- 1. 滤波 ----------------
    def filter_points(self, scan):
        """ranges -> [(x, y, r)]；剔除非有限值、r < min_range（车身自身遮挡）、r > max_range（超量程）。"""
        r_min = float(self.p['min_range'])
        r_max = float(self.p['max_range'])
        pts = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < r_min or r > r_max:
                continue
            ang = scan.angle_min + i * scan.angle_increment
            pts.append((r * math.cos(ang), r * math.sin(ang), float(r)))
        return pts

    # ---------------- 2. 断点分割 ----------------
    def split_clusters(self, points):
        """相邻点欧氏距离 > split_dist 处断开；远处按 r*angle_inc 自适应放宽；处理 ±pi 首尾相接。"""
        n = len(points)
        if n == 0:
            return []
        if n == 1:
            return [list(points)]
        base = float(self.p['split_dist'])
        factor = float(self.p['adaptive_split_factor'])
        a_inc = self._angle_inc

        def thr_of(r0, r1):
            if a_inc > 0.0:
                return max(base, factor * min(r0, r1) * a_inc)
            return base

        clusters = [[points[0]]]
        for i in range(1, n):
            x0, y0, r0 = points[i - 1]
            x1, y1, r1 = points[i]
            if math.hypot(x1 - x0, y1 - y0) > thr_of(r0, r1):
                clusters.append([points[i]])
            else:
                clusters[-1].append(points[i])
        if len(clusters) > 1:
            x0, y0, r0 = points[-1]
            x1, y1, r1 = points[0]
            if math.hypot(x1 - x0, y1 - y0) <= thr_of(r0, r1):
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()
        return clusters

    # ---------------- 簇几何 ----------------
    @staticmethod
    def _width(cluster):
        """簇宽：簇内点对最大距离（≈ 腿的弦长 / 首尾点距离）。"""
        if len(cluster) < 2:
            return 0.0
        best = 0.0
        for i in range(len(cluster)):
            xi, yi, _ = cluster[i]
            for j in range(i + 1, len(cluster)):
                xj, yj, _ = cluster[j]
                d = math.hypot(xi - xj, yi - yj)
                if d > best:
                    best = d
        return best

    @staticmethod
    def _centroid(cluster):
        n = float(len(cluster))
        return (sum(p[0] for p in cluster) / n, sum(p[1] for p in cluster) / n)

    @staticmethod
    def _rspread(cluster):
        """簇内各点到雷达的距离跨度（max r - min r）。"""
        rs = [p[2] for p in cluster]
        return max(rs) - min(rs)

    # ---------------- 3. 腿部判定 ----------------
    def is_leg(self, cluster):
        """宽在 [leg_width_min, leg_width_max]、点数 >= leg_min_points，且径向跨度 <= leg_rspread_max。

        径向跨度这一条用来滤掉贴墙的墙碎片：墙被断点分割切出来的小段，宽约等于径向跨度；
        真正的腿（圆柱截面）径向跨度远小于弦宽。
        """
        if len(cluster) < int(self.p['leg_min_points']):
            return False
        if self._rspread(cluster) > self.p['leg_rspread_max']:
            return False
        return self.p['leg_width_min'] <= self._width(cluster) <= self.p['leg_width_max']

    def _is_sparse_leg(self, cluster):
        """远端两点回波：只作弱观测，不能独立确认有人。"""
        return (len(cluster) == 2 and len(cluster) < self.p['leg_min_points']
                and min(p[2] for p in cluster) >= self.p['sparse_leg_min_range']
                and self._rspread(cluster) <= self.p['sparse_leg_rspread_max']
                and self.p['leg_width_min'] <= self._width(cluster) <= self.p['sparse_leg_width_max'])

    def _is_wide(self, cluster):
        """宽簇（轮椅/助行器/长裙）：宽在 (leg_width_max, wide_cluster_max]、点够多、径向跨度小。"""
        if not self.p['wide_as_person'] or len(cluster) < int(self.p['wide_cluster_min_points']):
            return False
        if self._rspread(cluster) > self.p['leg_rspread_max']:
            return False
        return self.p['leg_width_max'] < self._width(cluster) <= self.p['wide_cluster_max']

    # ---------------- 4. 双腿配对 ----------------
    def _leg_owner(self, x, y):
        """判定单腿是否靠近已有目标。两条腿若各自有不同的近邻，保留为单腿。"""
        c, s, tx, ty = self._cur_tf
        mx, my = c*x - s*y + tx, s*x + c*y + ty
        distance, tid = min(
            ((math.hypot(mx-t.x[0], my-t.x[1]), t.id)
             for t in self.track_states if t.confirmed and t.misses <= self.p['publish_max_missed']),
            default=(math.inf, None))
        return tid if distance <= self.p['pair_owner_gate'] else None

    def pair_legs(self, legs):
        """两腿间距 pair_dist_min~max、距离相近、方位差不大 -> 一个人；剩下单腿兜底。"""
        feats = []
        for c in legs:
            cx, cy = self._centroid(c)
            feats.append({'x': cx, 'y': cy, 'r': math.hypot(cx, cy),
                          'theta': math.atan2(cy, cx), 'points': len(c),
                          'owner': self._leg_owner(cx, cy)})

        dmin = float(self.p['pair_dist_min'])
        dmax = float(self.p['pair_dist_max'])
        rdiff_max = float(self.p['pair_range_diff_max'])
        ang_max = math.radians(float(self.p['pair_angle_diff_max_deg']))
        typical = float(self.p['pair_typical_dist'])
        norm = max(1e-6, float(self.p['pair_cost_norm']))
        floor = float(self.p['pair_confidence_floor'])

        pairs = []
        for i in range(len(feats)):
            for j in range(i + 1, len(feats)):
                a, b = feats[i], feats[j]
                if (a['owner'] is not None and b['owner'] is not None
                        and a['owner'] != b['owner']):
                    continue
                d = math.hypot(a['x'] - b['x'], a['y'] - b['y'])
                rd = abs(a['r'] - b['r'])
                if d <= 0.0 or not (dmin <= d <= dmax) or rd > rdiff_max:
                    continue
                if (min(a['points'], b['points']) <= self.p['leg_min_points']
                        and min(a['r'], b['r']) >= self.p['sparse_leg_min_range']
                        and d > self.p['sparse_pair_dist_max']):
                    continue
                dth = abs(math.atan2(math.sin(a['theta'] - b['theta']),
                                     math.cos(a['theta'] - b['theta'])))
                if dth > ang_max:
                    continue
                pairs.append((rd + abs(d - typical), i, j, d))
        pairs.sort(key=lambda t: t[0])

        people, used = [], set()
        for cost, i, j, d in pairs:
            if i in used or j in used:
                continue
            used.update((i, j))
            a, b = feats[i], feats[j]
            conf = max(floor, min(1.0, 1.0 - cost / norm))
            people.append({'x': 0.5 * (a['x'] + b['x']), 'y': 0.5 * (a['y'] + b['y']),
                           'conf': conf, 'kind': 1,
                           'axis': ((a['x']-b['x']) / d, (a['y']-b['y']) / d)})
        if self.p['allow_single_leg']:
            for i, a in enumerate(feats):
                if i not in used:
                    people.append({'x': a['x'], 'y': a['y'],
                                   'conf': float(self.p['single_leg_confidence']), 'kind': 0})
        return people

    # ---------------- TF / 房间 ----------------
    def _lookup_tf(self, header):
        """雷达坐标系 -> output_frame 的 2D 变换 (cos, sin, tx, ty)；取不到返回 None。"""
        out_frame = self.p['output_frame']
        if header.frame_id == out_frame:
            return (1.0, 0.0, 0.0, 0.0)
        if self.tf_buffer is None or not header.frame_id:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                out_frame, header.frame_id, Time.from_msg(header.stamp),
                timeout=Duration(seconds=self.p['tf_timeout_sec']))
        except TransformException as exc:
            if not self._tf_warned:
                self.get_logger().warn(
                    '缺少 %s<-%s 的采样时刻 TF，跳过扫描: %s' %
                    (out_frame, header.frame_id, exc))
                self._tf_warned = True
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._tf_warned = False
        return (math.cos(yaw), math.sin(yaw),
                tf.transform.translation.x, tf.transform.translation.y)

    def room_of(self, x, y):
        """最近房门归属；超过 room_max_dist 返回 ''（与 P3 的 zone_manager 一致）。"""
        best, best_d = '', 1e9
        for r in self.rooms:
            door = r.get('door')
            if not door or len(door) < 2:
                continue
            d = math.hypot(x - float(door[0]), y - float(door[1]))
            if d < best_d:
                best, best_d = str(r.get('id', '')), d
        return best if best_d <= float(self.p['room_max_dist']) else ''

    # ---------------- 5. 跟踪 ----------------
    def _adjust(self, det, t):
        """按两腿连线（缺失时用速度法线）将单腿观测换算为人体中心。"""
        zx, zy = float(det[0]), float(det[1])
        if det[3] not in (0, 3):
            return np.array([zx, zy], dtype=np.float64)
        h = float(self.p['single_leg_offset'])
        vx, vy = float(t.x[2]), float(t.x[3])
        sp = math.hypot(vx, vy)
        # 折返时速度很小，速度法线容易转向。优先沿最近实测双腿连线补偿。
        if t.leg_axis is not None and t.last_time - t.axis_time <= self.p['leg_axis_max_age']:
            px, py = t.leg_axis
        elif sp > 0 and sp >= self.p['single_leg_speed_min']:
            px, py = -vy / sp, vx / sp
        else:
            return np.array([zx, zy], dtype=np.float64)
        s = (zx - float(t.x[0])) * px + (zy - float(t.x[1])) * py
        if (abs(s) < float(self.p['single_leg_offset_ratio_min']) * h or
                abs(s) > float(self.p['single_leg_offset_ratio_max']) * h):
            return np.array([zx, zy], dtype=np.float64)
        sign = 1.0 if s > 0.0 else -1.0
        return np.array([zx - sign * h * px, zy - sign * h * py], dtype=np.float64)

    def _r_extra(self, kind):
        """单腿检测的附加观测方差（比成对检测更不可信）。"""
        if kind in (0, 3):
            sig = float(self.p['single_leg_sigma'])
            base = float(self.p['obs_noise'])
            return max(0.0, sig * sig - base * base)
        return 0.0

    def _associate(self, dets):
        """马氏距离代价 + 匈牙利；欧氏 > assoc_gate 或 马氏² > mahalanobis_gate² 不配对。"""
        states = self.track_states
        if not states or not dets:
            return []
        big = 1e6
        gate = float(self.p['assoc_gate'])
        maha = float(self.p['mahalanobis_gate'])
        pen = float(self.p['direction_penalty'])
        sp_min = float(self.p['direction_speed_min'])
        igate = min(gate, float(self.p['init_assoc_gate']))
        cost = np.full((len(states), len(dets)), big, dtype=np.float64)
        for i, t in enumerate(states):
            v = t.x[2:4]
            speed = float(math.hypot(v[0], v[1]))
            g_i = gate if t.confirmed else igate
            for j, d in enumerate(dets):
                if d[3] == 3 and not t.confirmed:
                    continue
                z = self._adjust(d, t)
                y, S = t.innovation(z, self._r_extra(d[3]))
                eu = float(math.hypot(y[0], y[1]))
                if eu > g_i:
                    continue
                m2 = float(y @ np.linalg.inv(S) @ y)
                if m2 > maha * maha:
                    continue
                c = math.sqrt(m2)
                if pen > 0.0 and speed > sp_min and eu > 1e-6:
                    cosang = float(y[0] * v[0] + y[1] * v[1]) / (eu * speed)
                    if cosang < 0.0:
                        c += pen * (-cosang)   # 往轨迹反方向跳的检测加罚，防两人对向交错串号
                if c <= self.p['assoc_cost_max']:
                    cost[i, j] = c
        if HAS_SCIPY:
            rows, cols = linear_sum_assignment(cost)
            cmax = float(self.p['assoc_cost_max'])
            # 代价超过 assoc_cost_max 的配对宁可放弃（让轨迹滑行），不要硬抢别人的检测
            return [(int(r), int(c)) for r, c in zip(rows, cols) if cost[r, c] <= cmax]
        # 没装 scipy 时的兜底：贪心取最小代价
        cmax = float(self.p['assoc_cost_max'])
        pairs = sorted((cost[i, j], i, j)
                       for i in range(len(states)) for j in range(len(dets))
                       if cost[i, j] <= cmax)
        rt, ct, out = set(), set(), []
        for _, i, j in pairs:
            if i in rt or j in ct:
                continue
            rt.add(i)
            ct.add(j)
            out.append((i, j))
        return out

    def update_tracks(self, people, stamp):
        """预测 -> 关联 -> 更新/新建/删除 -> 生成 Track 消息列表。"""
        sec = stamp.sec + stamp.nanosec * 1e-9
        tf2d = self._cur_tf
        dets = []
        for p in people:
            if p['conf'] < float(self.p['min_det_confidence']):
                continue
            x, y = p['x'], p['y']
            c, s, tx, ty = tf2d
            x, y = c * x - s * y + tx, s * x + c * y + ty
            axis = p.get('axis')
            if axis is not None:
                ax, ay = axis
                axis = (c * ax - s * ay, s * ax + c * ay)
            dets.append((float(x), float(y), float(p['conf']), int(p['kind']), axis))

        max_dt = float(self.p['max_predict_dt'])
        for t in self.track_states:
            dt = sec - t.last_time
            if 0 < dt <= max_dt:
                t.predict(dt, float(self.p['proc_noise']))
                t.last_time = sec

        matches = self._associate(dets)
        confirm = int(self.p['confirm_hits'])
        used_t, used_d = set(), set()
        for i, j in matches:
            t = self.track_states[i]
            z = self._adjust(dets[j], t)
            t.update(z, self._r_extra(dets[j][3]))
            t.hits += 1
            t.consec += 1
            t.misses = 0
            t.det_conf = dets[j][2]
            t.kind = dets[j][3]
            if dets[j][4] is not None:
                t.leg_axis, t.axis_time = dets[j][4], sec
            elif (t.leg_axis is not None and sec - t.axis_time <= self.p['leg_axis_max_age']
                  and math.dist(dets[j][:2], z) > 0):
                # 仅实际匹配且符合横向偏移的单腿，才延续这条轴的有效期。
                t.axis_time = sec
            if t.consec >= confirm:
                t.confirmed = True
            used_t.add(i)
            used_d.add(j)
        for i, t in enumerate(self.track_states):
            if i not in used_t:
                t.misses += 1
                t.consec = 0
        sep = float(self.p['spawn_min_sep'])
        for j, d in enumerate(dets):
            if j in used_d:
                continue
            if d[3] == 3:
                continue                      # 两点弱观测绝不建轨
            if d[3] == 0 and not self.p['init_from_single_leg']:
                continue                      # 单腿检测不新建轨迹
            if d[3] == 2 and not self.p['init_from_wide']:
                continue                      # 宽簇不新建轨迹
            if any(math.hypot(d[0] - t.x[0], d[1] - t.x[1]) < sep for t in self.track_states):
                continue                      # 离已有轨迹太近：视为重影，不新建
            state = _TrackState(self.next_id, d, sec, self._kf_cfg)
            if d[4] is not None:
                state.leg_axis, state.axis_time = d[4], sec
            state.confirmed = confirm <= 1
            self.track_states.append(state)
            self.next_id += 1
        self.track_states = [t for t in self.track_states
                             if t.misses < int(self.p['max_misses'])]

        out = []
        max_missed = int(self.p['publish_max_missed'])
        h_min = float(self.p['heading_speed_min'])
        for t in self.track_states:
            if not t.confirmed or t.misses > max_missed:
                continue                      # 未确认 / 丢失过久的不对外发
            vx, vy = float(t.x[2]), float(t.x[3])
            sp = math.hypot(vx, vy)
            if sp > h_min:
                t.heading = math.atan2(vy, vx)
            tr = Track()
            tr.id = t.id
            tr.x = float(t.x[0])
            tr.y = float(t.x[1])
            tr.vx = vx
            tr.vy = vy
            tr.speed = sp
            tr.heading = float(t.heading)
            tr.room = self.room_of(tr.x, tr.y)
            out.append(tr)
        return out

    def on_scan(self, msg):
        now = time.monotonic()
        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 10**9 or not (stamp.sec or stamp.nanosec):
            self.get_logger().warn('忽略零值或非法扫描时间戳', throttle_duration_sec=5.0)
            return
        restart = (self._last_scan_wall is not None and
                   now - self._last_scan_wall > self.p['clear_after_sec'])
        if self._last_stamp is not None and not restart:
            dt_ns = ((stamp.sec - self._last_stamp.sec) * 10**9
                     + stamp.nanosec - self._last_stamp.nanosec)
            if dt_ns <= 0:
                return  # 重复/乱序扫描不能再次累计命中或倒退滤波时间
            restart = dt_ns > self.p['max_predict_dt'] * 1e9
        tf = self._lookup_tf(msg.header)
        if tf is None:
            # 不修改上次成功采样的时间戳，断流清空消息仍需使用它。
            return
        if restart:
            self.track_states.clear()
        self._angle_inc = msg.angle_increment
        self._cur_tf = tf

        points = self.filter_points(msg)                 # TODO(P2-1) 滤波
        clusters = self.split_clusters(points)           # TODO(P2-2) 断点分割/聚类
        legs = [c for c in clusters if self.is_leg(c)]   # TODO(P2-3) 腿部判定
        wides = [c for c in clusters if self._is_wide(c)]
        people = self.pair_legs(legs)                    # TODO(P2-4) 双腿配对
        if self.p['allow_single_leg'] and any(t.confirmed for t in self.track_states):
            for c in clusters:
                if self._is_sparse_leg(c):
                    cx, cy = self._centroid(c)
                    people.append({'x': cx, 'y': cy,
                                   'conf': self.p['single_leg_confidence'], 'kind': 3})
        for c in wides:                                  # 轮椅/助行器：单独当"有人"
            cx, cy = self._centroid(c)
            people.append({'x': cx, 'y': cy,
                           'conf': float(self.p['wide_cluster_confidence']), 'kind': 2})
        self.tracks = self.update_tracks(people, msg.header.stamp)   # TODO(P2-5) 跟踪
        self._last_scan_wall = now
        self._last_stamp = stamp
        self.publish()

    def check_stale(self):
        if (self.tracks and self._last_scan_wall is not None and
                time.monotonic() - self._last_scan_wall > self.p['track_stale_timeout']):
            self.tracks = []
            self.publish()

    def publish(self):
        out = TrackArray()
        out.header.frame_id = self.p['output_frame']
        out.tracks = list(self.tracks)
        out.header.stamp = self._last_stamp
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    # TransformListener 使用独立可重入回调组；查 TF 时另一线程可接收刚到的变换。
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
