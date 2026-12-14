#!/usr/bin/env python3
# 假数据源（负责人：P6）
# 发布一条在走廊来回走动的合成轨迹，用于无车开发
#
# 用法：
#   ros2 run nightwatch_tools fake_publisher
#   ros2 run nightwatch_tools fake_publisher --ros-args -p mode:=exit
#
# mode: wander（来回走，默认） | normal（走一趟就停） | exit（走到门口停住）

import math

import rclpy
from rclpy.node import Node

from nightwatch_msgs.msg import Track, TrackArray


class FakePublisher(Node):

    def __init__(self):
        super().__init__('fake_publisher')
        self.declare_parameter('mode', 'wander')
        self.declare_parameter('speed', 0.4)
        self.declare_parameter('x_min', 3.0)
        self.declare_parameter('x_max', 15.0)
        self.declare_parameter('y', 0.5)
        self.mode = self.get_parameter('mode').value
        self.speed = self.get_parameter('speed').value
        self.x_min = self.get_parameter('x_min').value
        self.x_max = self.get_parameter('x_max').value
        self.y = self.get_parameter('y').value

        self.x = self.x_min
        self.dir = 1.0
        self.room = '302'
        self.pub = self.create_publisher(TrackArray, '/tracks', 10)
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info('fake_publisher 启动，mode=%s' % self.mode)

    def tick(self):
        dt = 0.1
        if self.mode == 'normal':
            # 走一趟到 x_max 就停住
            self.x = min(self.x + self.speed * dt, self.x_max)
            vx = self.speed if self.x < self.x_max else 0.0
        elif self.mode == 'exit':
            # 一路走到出口（x=23）然后停住
            self.x = min(self.x + self.speed * dt, 23.0)
            vx = self.speed if self.x < 23.0 else 0.0
        else:
            # wander：在 [x_min, x_max] 之间来回
            self.x += self.dir * self.speed * dt
            if self.x > self.x_max:
                self.x, self.dir = self.x_max, -1.0
            elif self.x < self.x_min:
                self.x, self.dir = self.x_min, 1.0
            vx = self.dir * self.speed

        t = Track()
        t.id = 1
        t.x = float(self.x)
        t.y = float(self.y)
        t.vx = float(vx)
        t.vy = 0.0
        t.speed = abs(vx)
        t.heading = 0.0 if vx >= 0 else math.pi
        t.room = self.room

        out = TrackArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        out.tracks = [t]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = FakePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
