#!/usr/bin/env python3
# odom -> base_footprint 的 TF 广播（负责人：P1 车长）
#
# 说明：官方 fishbot_nav 用 C++ 的 odom2tf；这里用 Python 等价实现，
# 把 /odom 的位姿广播成 TF，供 Nav2 与感知使用。
# 订阅使用 SensorDataQoS（BestEffort），兼容可靠/尽力两种发布端。

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class Odom2Tf(Node):

    def __init__(self):
        super().__init__('odom2tf')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('fallback_parent_frame', 'odom')
        self.declare_parameter('fallback_child_frame', 'base_footprint')

        topic = str(self.get_parameter('odom_topic').value)
        self.fallback_parent = str(
            self.get_parameter('fallback_parent_frame').value)
        self.fallback_child = str(
            self.get_parameter('fallback_child_frame').value)

        self.broadcaster = TransformBroadcaster(self)
        self._warned_child = False
        self.sub = self.create_subscription(
            Odometry, topic, self.on_odom, qos_profile_sensor_data)
        self.get_logger().info('odom2tf 已启动，订阅 %s' % topic)

    def on_odom(self, msg):
        parent = msg.header.frame_id or self.fallback_parent
        # 始终用 base_footprint 作为 TF 的子坐标系：URDF 里 base_footprint -> base_link，
        # 如果固件把 child_frame_id 设成 base_link，会出现两个父节点导致 TF 冲突。
        child = self.fallback_child
        if msg.child_frame_id and msg.child_frame_id != child:
            if not self._warned_child:
                self._warned_child = True
                self.get_logger().warn(
                    'odom child_frame_id=%s，已按 %s 广播' % (
                        msg.child_frame_id, child))
        pose = msg.pose.pose

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = pose.position.x
        t.transform.translation.y = pose.position.y
        t.transform.translation.z = pose.position.z
        t.transform.rotation.x = pose.orientation.x
        t.transform.rotation.y = pose.orientation.y
        t.transform.rotation.z = pose.orientation.z
        t.transform.rotation.w = pose.orientation.w
        self.broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = Odom2Tf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
