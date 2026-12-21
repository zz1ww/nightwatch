#!/usr/bin/env python3
# 开发用假雷达（P2 调试用，不参与真车链路）
# 发布：/scan (10 Hz) + 静态 TF map->odom->base_footprint->laser_link + 真值 /sim/gt_people
# 场景 scenario: idle | single | cross3
#
# cross3：3 条平行道 y=0.35 / 0.95 / 1.55，各自沿 x 往返（前两人相向，第三人慢一点），
# 在 x 方向不断交叉相遇。为了让三人的腿不互相粘连，假走廊比 zones.yaml 的 [0,1] 宽一些
# （y∈[-0.5,2.0]），仅用于开发调试；真车数据以实际 /scan 为准。

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseArray, Pose, TransformStamped
from tf2_ros import StaticTransformBroadcaster

# 路线在 map 坐标系：((x0, y0, x1, y1), speed m/s)，往返走
SCENARIOS = {
    'idle': [],
    'single': [((2.0, 0.5, 6.5, 0.5), 0.4)],
    'cross3': [((2.0, 0.35, 6.5, 0.35), 0.5),
               ((6.5, 0.95, 2.0, 0.95), 0.5),
               ((6.5, 1.55, 2.0, 1.55), 0.45)],
}


class FakeScanNode(Node):
    def __init__(self):
        super().__init__('fake_scan_node')
        defaults = {
            'scenario': 'cross3', 'n_beams': 720, 'rate': 10.0,
            'range_max': 8.0, 'range_noise': 0.01,
            'corridor_x_min': 0.0, 'corridor_x_max': 24.0,
            'corridor_y_min': -0.5, 'corridor_y_max': 2.0,
            'robot_x': 1.0, 'robot_y': 0.5,
            'leg_half_spacing': 0.17, 'leg_radius': 0.06,
            'inject_self_occlusion': True, 'self_occ_half_angle_deg': 4.5,
            'self_occ_range_min': 0.05, 'self_occ_range_max': 0.14,
            'far_noise_beams': 8, 'far_noise_range_min': 6.2,
            'publish_static_tf': True,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in defaults}

        self.routes = SCENARIOS.get(self.p['scenario'], SCENARIOS['cross3'])
        self.n_beams = int(self.p['n_beams'])
        self.rate = float(self.p['rate'])
        self.range_max = float(self.p['range_max'])
        self.noise = float(self.p['range_noise'])
        self.rx = float(self.p['robot_x'])
        self.ry = float(self.p['robot_y'])
        self.leg_half = float(self.p['leg_half_spacing'])
        self.leg_radius = float(self.p['leg_radius'])
        self.angle_min = -math.pi
        self.angle_inc = 2.0 * math.pi / self.n_beams
        self.rng = np.random.default_rng(42)

        if self.p['publish_static_tf']:
            self._publish_static_tf()

        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.gt_pub = self.create_publisher(PoseArray, '/sim/gt_people', 10)
        self.start = self.get_clock().now()
        self.timer = self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info('fake_scan_node 启动，scenario=%s' % self.p['scenario'])

    def _publish_static_tf(self):
        br = StaticTransformBroadcaster(self)
        now = self.get_clock().now().to_msg()
        chain = [('map', 'odom', 0.0, 0.0),
                 ('odom', 'base_footprint', self.rx, self.ry),
                 ('base_footprint', 'laser_link', 0.0, 0.0)]
        out = []
        for parent, child, tx, ty in chain:
            ts = TransformStamped()
            ts.header.stamp = now
            ts.header.frame_id = parent
            ts.child_frame_id = child
            ts.transform.translation.x = tx
            ts.transform.translation.y = ty
            ts.transform.rotation.w = 1.0
            out.append(ts)
        br.sendTransform(out)

    def _people(self, t):
        centers, legs_map = [], []
        for (x0, y0, x1, y1), speed in self.routes:
            L = math.hypot(x1 - x0, y1 - y0)
            phase = (speed * t) % (2.0 * L)
            s = phase if phase <= L else 2.0 * L - phase
            ux, uy = (x1 - x0) / L, (y1 - y0) / L
            cx, cy = x0 + ux * s, y0 + uy * s
            centers.append((cx, cy))
            px, py = -uy * self.leg_half, ux * self.leg_half
            legs_map.append((cx + px, cy + py))
            legs_map.append((cx - px, cy - py))
        return centers, legs_map

    def _cast(self, angles, legs_map):
        dx, dy = np.cos(angles), np.sin(angles)
        xmin = float(self.p['corridor_x_min']) - self.rx
        xmax = float(self.p['corridor_x_max']) - self.rx
        ymin = float(self.p['corridor_y_min']) - self.ry
        ymax = float(self.p['corridor_y_max']) - self.ry
        dist = np.full(angles.size, np.inf)
        for wy in (ymin, ymax):
            with np.errstate(divide='ignore', invalid='ignore'):
                t = wy / dy
            ok = np.isfinite(t) & (t > 0.0) & (t * dx >= xmin) & (t * dx <= xmax)
            dist = np.where(ok, np.minimum(dist, t), dist)
        for wx in (xmin, xmax):
            with np.errstate(divide='ignore', invalid='ignore'):
                t = wx / dx
            ok = np.isfinite(t) & (t > 0.0) & (t * dy >= ymin) & (t * dy <= ymax)
            dist = np.where(ok, np.minimum(dist, t), dist)
        r = self.leg_radius
        for mx, my in legs_map:
            lx, ly = mx - self.rx, my - self.ry
            b = dx * lx + dy * ly
            disc = b * b - (lx * lx + ly * ly - r * r)
            ok = (disc >= 0.0) & (b > 0.0)
            t = b - np.sqrt(np.where(ok, disc, 0.0))
            good = ok & (t > 0.0)
            dist = np.where(good, np.minimum(dist, t), dist)
        return dist

    def on_timer(self):
        now = self.get_clock().now()
        t = (now - self.start).nanoseconds * 1e-9
        centers, legs_map = self._people(t)
        angles = self.angle_min + np.arange(self.n_beams) * self.angle_inc
        dist = self._cast(angles, legs_map)

        finite = np.isfinite(dist)
        dist[finite] += self.rng.normal(0.0, self.noise, size=int(finite.sum()))
        dist[(dist > self.range_max) | (dist <= 0.0)] = np.inf

        if self.p['inject_self_occlusion']:          # 背后车身 < 0.15 m，应被滤波剔除
            half = math.radians(float(self.p['self_occ_half_angle_deg']))
            back = np.abs(angles) > (math.pi - half)
            if back.any():
                dist[back] = self.rng.uniform(
                    float(self.p['self_occ_range_min']),
                    float(self.p['self_occ_range_max']), size=int(back.sum()))
        n_far = int(self.p['far_noise_beams'])
        if n_far > 0:                                # > 6 m 噪点，应被滤波剔除
            idx = self.rng.choice(self.n_beams, size=n_far, replace=False)
            dist[idx] = self.rng.uniform(
                float(self.p['far_noise_range_min']), self.range_max, size=n_far)

        msg = LaserScan()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'laser_link'
        msg.angle_min = self.angle_min
        msg.angle_increment = self.angle_inc
        msg.angle_max = self.angle_min + (self.n_beams - 1) * self.angle_inc
        msg.time_increment = (1.0 / self.rate) / self.n_beams
        msg.scan_time = 1.0 / self.rate
        msg.range_min = 0.05
        msg.range_max = self.range_max
        msg.ranges = dist.tolist()
        self.pub.publish(msg)

        gt = PoseArray()
        gt.header.stamp = msg.header.stamp
        gt.header.frame_id = 'map'
        for cx, cy in centers:
            pose = Pose()
            pose.position.x = float(cx)
            pose.position.y = float(cy)
            pose.orientation.w = 1.0
            gt.poses.append(pose)
        self.gt_pub.publish(gt)


def main(args=None):
    rclpy.init(args=args)
    node = FakeScanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
