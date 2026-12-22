#!/usr/bin/env python3
# 巡查模块（负责人：P1 车长）
# 职责：沿 Nav2 航点循环巡查；发现目标就驻留观察；出现 L3 就原地驻守
#
# 订阅：/tracks（TrackArray，map 坐标系）、/behavior_state（BehaviorStateArray）
# 动作：nav2_msgs/FollowWaypoints（/follow_waypoints）
# 说明：行驶由 Nav2 控制并发布 /cmd_vel；本节点不直接发速度，避免和 Nav2 抢话题。
#       取消航点任务（cancel）就是“停车观察”，恢复时从当前航点继续。

import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus

from nightwatch_msgs.msg import BehaviorStateArray, TrackArray
from nightwatch_patrol.patrol_logic import (
    STATE_HOLD, STATE_IDLE, STATE_NAMES, STATE_OBSERVE, STATE_PATROL,
    nearest_track_distance, state_after, waypoints_from_arrays)

try:
    from nav2_msgs.action import FollowWaypoints
    HAS_NAV2_MSGS = True
except Exception:                       # 没装 Nav2 时允许节点空跑/调试
    FollowWaypoints = None
    HAS_NAV2_MSGS = False

try:
    from tf2_ros import Buffer, TransformListener
    HAS_TF2 = True
except Exception:
    Buffer = None
    TransformListener = None
    HAS_TF2 = False

LARGE = 1.0e9


class PatrolNode(Node):

    def __init__(self):
        super().__init__('patrol_node')

        # ---------------- 参数 ----------------
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('observe_radius', 3.0)
        self.declare_parameter('observe_grace', 3.0)
        self.declare_parameter('hold_grace', 2.0)
        self.declare_parameter('loop_pause', 2.0)
        self.declare_parameter('dwell_timeout', 300.0)
        self.declare_parameter('loop_period', 180.0)
        self.declare_parameter('max_linear', 0.3)
        self.declare_parameter('max_angular', 0.8)
        self.declare_parameter('waypoints_x', [])
        self.declare_parameter('waypoints_y', [])
        self.declare_parameter('waypoints_yaw', [])

        self.frame_id = str(self.get_parameter('frame_id').value)
        self.base_frame = str(self.get_parameter('robot_base_frame').value)
        self.observe_radius = max(
            0.0, float(self.get_parameter('observe_radius').value))
        self.observe_grace = max(
            0.0, float(self.get_parameter('observe_grace').value))
        self.hold_grace = max(
            0.0, float(self.get_parameter('hold_grace').value))
        self.loop_pause = max(
            0.0, float(self.get_parameter('loop_pause').value))
        self.dwell_timeout = max(
            0.0, float(self.get_parameter('dwell_timeout').value))
        self.loop_period = max(
            0.0, float(self.get_parameter('loop_period').value))

        xs = list(self.get_parameter('waypoints_x').value or [])
        ys = list(self.get_parameter('waypoints_y').value or [])
        yaws = list(self.get_parameter('waypoints_yaw').value or [])
        self.waypoints = waypoints_from_arrays(xs, ys, yaws)
        if len(xs) != len(ys) or len(xs) != len(yaws):
            self.get_logger().warn(
                'waypoints_x/y/yaw 长度不一致：%d/%d/%d，按最短截断' % (
                    len(xs), len(ys), len(yaws)))

        # ---------------- 状态 ----------------
        self.state = STATE_IDLE
        self.tracks_xy = []
        self.max_level = 0
        self.last_person = -LARGE
        self.last_l3 = -LARGE
        self.observe_started = 0.0
        self.dwell_warned = False

        # Nav2 动作客户端
        self._client = None
        if HAS_NAV2_MSGS:
            self._client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        else:
            self.get_logger().warn('未找到 nav2_msgs，巡查节点只会空转')

        # 机器人位姿（map -> base_link），用于判断目标距离
        self.tf_buffer = None
        self.tf_listener = None
        if HAS_TF2:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        else:
            self.get_logger().warn('未找到 tf2_ros，无法计算机器人位置；'
                                   '有轨迹时将保守地进入观察')

        self._goal_handle = None
        self._result_future = None
        self._goal_active = False
        self._goal_offset = 0
        self._next_index = 0
        self._goal_sent_at = 0.0
        self._next_goal_time = 0.0

        self.sub_tracks = self.create_subscription(
            TrackArray, '/tracks', self.on_tracks, 10)
        self.sub_state = self.create_subscription(
            BehaviorStateArray, '/behavior_state', self.on_state, 10)
        self.timer = self.create_timer(0.1, self.tick)
        self._nav_warned_at = 0.0

        self.get_logger().info(
            'patrol_node 已启动：%d 个航点，observe_radius=%.1f m，'
            'observe_grace=%.1f s，hold_grace=%.1f s' % (
                len(self.waypoints), self.observe_radius,
                self.observe_grace, self.hold_grace))
        if not self.waypoints:
            self.get_logger().warn('没有配置航点（waypoints_x/y/yaw），巡查不会开始')

    # ---------------- 输入回调 ----------------

    def on_tracks(self, msg):
        self.tracks_xy = [(float(t.x), float(t.y)) for t in msg.tracks]

    def on_state(self, msg):
        self.max_level = max([int(s.level) for s in msg.states], default=0)

    # ---------------- 位姿 ----------------

    def _robot_xy(self):
        if not HAS_TF2 or self.tf_buffer is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.frame_id, self.base_frame, Time())
        except Exception:
            return None
        tr = tf.transform.translation
        return (float(tr.x), float(tr.y))

    # ---------------- 主循环 ----------------

    def tick(self):
        now = time.monotonic()

        robot_xy = self._robot_xy()
        dist = nearest_track_distance(robot_xy, self.tracks_xy)
        if robot_xy is None:
            # 还没拿到 TF：有轨迹就保守地停下来观察，避免盲走
            near = bool(self.tracks_xy)
        else:
            near = dist is not None and dist <= self.observe_radius
        if near:
            self.last_person = now
        if self.max_level >= 3:
            self.last_l3 = now

        nav_ready = self._nav_ready()
        person_gone_for = now - self.last_person if self.last_person > 0 else LARGE
        l3_gone_for = now - self.last_l3 if self.last_l3 > 0 else LARGE

        new_state = state_after(
            self.state, nav_ready, near, self.max_level,
            person_gone_for, l3_gone_for,
            self.observe_grace, self.hold_grace)

        if new_state != self.state:
            self.get_logger().info('状态切换 %s -> %s' % (
                STATE_NAMES.get(self.state, '?'), STATE_NAMES.get(new_state, '?')))
            prev_state = self.state
            self.state = new_state
            if new_state != STATE_PATROL:
                self._cancel_goal()
            else:
                # 从观察/驻守恢复时立即可以发车；正常完成一圈则等 loop_pause
                if prev_state in (STATE_OBSERVE, STATE_HOLD):
                    self._next_goal_time = now
            if new_state == STATE_OBSERVE:
                self.observe_started = now
                self.dwell_warned = False

        if self.state == STATE_OBSERVE and not self.dwell_warned:
            if self.dwell_timeout > 0 and now - self.observe_started >= self.dwell_timeout:
                self.dwell_warned = True
                self.get_logger().warn(
                    '驻留观察超过 %.0f 秒（dwell_timeout），继续观察' % self.dwell_timeout)

        if (self.state == STATE_PATROL and not self._goal_active
                and now >= self._next_goal_time and self._nav_ready()):
            self._send_goal(now)

    def _nav_ready(self):
        if not HAS_NAV2_MSGS or self._client is None or not self.waypoints:
            return False
        try:
            ready = bool(self._client.server_is_ready())
        except Exception:
            ready = False
        now = time.monotonic()
        if not ready and self.waypoints and now - self._nav_warned_at > 10.0:
            self._nav_warned_at = now
            self.get_logger().warn('等待 Nav2 的 follow_waypoints 动作服务器...')
        return ready

    # ---------------- Nav2 动作 ----------------

    def _make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return pose

    def _send_goal(self, now):
        if not self.waypoints:
            return
        start = self._next_index
        if start < 0 or start >= len(self.waypoints):
            start = 0
        poses = [self._make_pose(*wp) for wp in self.waypoints[start:]]
        goal = FollowWaypoints.Goal()
        goal.poses = poses
        self._goal_offset = start
        self._goal_active = True
        self._goal_sent_at = now
        self.get_logger().info('开始巡查：第 %d 个航点起，共 %d 个' % (
            start + 1, len(self.waypoints)))
        try:
            future = self._client.send_goal_async(
                goal, feedback_callback=self._on_feedback)
            future.add_done_callback(self._on_goal_response)
        except Exception as exc:
            self._goal_active = False
            self.get_logger().error('发送巡查目标失败: %s' % exc)
            self._next_goal_time = now + self.loop_pause

    def _on_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self._goal_active = False
            self.get_logger().error('巡查目标响应异常: %s' % exc)
            self._next_goal_time = time.monotonic() + self.loop_pause
            return
        if not handle.accepted:
            self._goal_active = False
            self.get_logger().warn('Nav2 拒绝了巡查目标')
            self._next_goal_time = time.monotonic() + self.loop_pause
            return
        self._goal_handle = handle
        self._result_future = handle.get_result_async()
        self._result_future.add_done_callback(self._on_goal_result)
        # 竞态：发车请求在途时刚好转入观察/驻守，接受后要立刻取消
        if self.state != STATE_PATROL:
            self.get_logger().info('巡查目标已被接受，但当前不在巡查状态，立即取消')
            self._cancel_goal()

    def _on_feedback(self, feedback_msg):
        try:
            idx = int(feedback_msg.feedback.current_waypoint)
        except (AttributeError, TypeError, ValueError):
            return
        if self.waypoints:
            self._next_index = min(
                len(self.waypoints) - 1, self._goal_offset + idx)

    def _on_goal_result(self, future):
        self._goal_active = False
        self._goal_handle = None
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().warn('读取巡查结果失败: %s' % exc)
            status = None
        now = time.monotonic()
        if status == GoalStatus.STATUS_SUCCEEDED:
            elapsed = now - self._goal_sent_at
            self.get_logger().info('一轮巡查完成，用时 %.1f 秒' % elapsed)
            if self.loop_period > 0 and elapsed > self.loop_period:
                self.get_logger().warn(
                    '本圈用时 %.0f 秒，超过 loop_period %.0f 秒' % (
                        elapsed, self.loop_period))
            self._next_index = 0
            self._next_goal_time = now + self.loop_pause
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info('巡查任务已取消（转入观察/驻守）')
            self._next_goal_time = now
        else:
            self.get_logger().warn('巡查任务异常结束 status=%s' % status)
            self._next_goal_time = now + self.loop_pause

    def _cancel_goal(self):
        handle = self._goal_handle
        if handle is None:
            return
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(self._on_cancel_response)
        except Exception as exc:
            self.get_logger().warn('取消巡查失败: %s' % exc)

    def _on_cancel_response(self, future):
        try:
            future.result()
        except Exception as exc:
            self.get_logger().warn('取消巡查响应异常: %s' % exc)


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node._goal_handle is not None:
                node._goal_handle.cancel_goal_async()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
