#!/usr/bin/env python3
"""最小 offboard 任务：起飞 -> 2m 悬停 10s -> 航点循环 -> 降落。

流程：INIT -> PREHEAT -> OFFBOARD -> ARM -> HOVER -> WAYPOINT -> LAND
接口（新版 MAVROS，无 /mavros 前缀）：
  订阅 /state, /local_position/pose
  发布 /setpoint_position/local
  服务 /set_mode (custom_mode), /cmd/arming (value)

航点：在下面的 WAYPOINTS 列表里填写 (x, y, z)，ENU 坐标，单位米，
      原点为起飞点，z 向上。留空列表则悬停后直接降落。
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool


# ===================== 在这里填写航点 (x, y, z) =====================
# 按飞行顺序排列。示例（当前先注释掉，填好后取消注释或改成你的值）：
#   (3.0, 0.0, 2.0),   # 向东 3 m
#   (3.0, 3.0, 2.0),   # 再向北 3 m
#   (0.0, 3.0, 2.0),   # 向西 3 m
#   (0.0, 0.0, 2.0),   # 回到起飞点上方
WAYPOINTS = [
    (3.0, 0.0, 2.0),
    (3.0, 3.0, 2.0),
    (0.0, 3.0, 2.0),
    (0.0, 0.0, 2.0),
]
# ====================================================================

# 到达判定：位置误差小于该值（米）并保持 WP_HOLD_SECONDS 才认为到点
WP_TOL = 0.5
WP_HOLD_SECONDS = 1.0


class OffboardDemo(Node):
    def __init__(self):
        super().__init__('offboard_demo')
        self.stage = 'INIT'
        self.state = None          # /state 最新值
        self.pose = None           # /local_position/pose 最新值
        self.setpoint = PoseStamped()
        self.preheat_start = None  # 开始发 setpoint 的时刻
        self.hover_start = None    # 进入悬停后误差达标时刻
        self.mode_future = None    # set_mode 的 future
        self.arm_future = None     # arming 的 future
        self.waypoints = [(float(x), float(y), float(z)) for x, y, z in WAYPOINTS]
        self.wp_index = 0          # 当前航点序号
        self.wp_ok_since = None    # 首次进入容差内的时刻

        # 订阅
        # /local_position/pose 是 MAVROS 高频数据流，用 BEST_EFFORT，必须显式匹配
        best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10,
        )
        self.create_subscription(State, '/state', self.cb_state, 10)
        self.create_subscription(PoseStamped, '/local_position/pose', self.cb_pose, best_effort)
        # 发布
        self.pub = self.create_publisher(PoseStamped, '/setpoint_position/local', 10)
        # 服务客户端
        self.mode_cli = self.create_client(SetMode, '/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/cmd/arming')

        # 20 Hz 主循环，全程不停止
        self.timer = self.create_timer(0.05, self.loop)
        self.get_logger().info('offboard_demo started')

    def cb_state(self, msg):
        self.state = msg

    def cb_pose(self, msg):
        self.pose = msg

    def publish_setpoint(self):
        self.setpoint.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.setpoint)

    def _set_waypoint(self, index):
        """把 setpoint 的位置改成第 index 个航点，姿态保持不变。"""
        wx, wy, wz = self.waypoints[index]
        self.setpoint.pose.position.x = wx
        self.setpoint.pose.position.y = wy
        self.setpoint.pose.position.z = wz

    def _request_land(self, reason):
        self.get_logger().info(f'[LAND] {reason}，请求降落')
        self.mode_future = self.mode_cli.call_async(
            SetMode.Request(custom_mode='AUTO.LAND'))
        self.stage = 'LAND'

    def _waypoint_error(self):
        """当前位置到当前航点的 3D 距离（米）。"""
        wx, wy, wz = self.waypoints[self.wp_index]
        p = self.pose.pose.position
        return math.sqrt((p.x - wx) ** 2 + (p.y - wy) ** 2 + (p.z - wz) ** 2)

    def loop(self):
        now = self.get_clock().now()

        # ---- INIT：等 state 和 pose 都收到，初始化目标点 ----
        if self.stage == 'INIT':
            if self.state is None or self.pose is None:
                return
            if not self.state.connected:
                self.get_logger().info('waiting for FCU connection...')
                return
            # 目标 = 当前位置，z 抬高 2m（ENU，z 向上）
            self.setpoint.pose = self.pose.pose
            self.setpoint.pose.position.z += 2.0
            self.preheat_start = now
            self.stage = 'PREHEAT'
            self.get_logger().info('[PREHEAT] 开始预热发送 setpoint')

        # ---- PREHEAT 及之后：持续发 setpoint，绝不能停 ----
        self.publish_setpoint()

        if self.stage == 'PREHEAT':
            if (now - self.preheat_start).nanoseconds / 1e9 >= 2.0:
                self.get_logger().info('[OFFBOARD] 请求切换 OFFBOARD')
                self.mode_future = self.mode_cli.call_async(
                    SetMode.Request(custom_mode='OFFBOARD'))
                self.stage = 'OFFBOARD'

        elif self.stage == 'OFFBOARD':
            if self.mode_future is None:
                return
            if self.mode_future.done():
                r = self.mode_future.result()
                if r.mode_sent:
                    self.get_logger().info('[ARM] 请求解锁')
                    self.arm_future = self.arm_cli.call_async(
                        CommandBool.Request(value=True))
                    self.stage = 'ARM'
                else:
                    self.get_logger().warn('OFFBOARD 切换失败，重试')
                    self.mode_future = self.mode_cli.call_async(
                        SetMode.Request(custom_mode='OFFBOARD'))

        elif self.stage == 'ARM':
            if self.arm_future is None:
                return
            if self.arm_future.done():
                r = self.arm_future.result()
                if r.success:
                    self.hover_start = now
                    self.stage = 'HOVER'
                    self.get_logger().info('[HOVER] 已解锁，悬停')
                else:
                    self.get_logger().warn('解锁失败，重试')
                    self.arm_future = self.arm_cli.call_async(
                        CommandBool.Request(value=True))

        elif self.stage == 'HOVER':
            # 位置误差（水平）< 0.5m 才算达标
            dx = self.pose.pose.position.x - self.setpoint.pose.position.x
            dy = self.pose.pose.position.y - self.setpoint.pose.position.y
            err = (dx * dx + dy * dy) ** 0.5
            if err < 0.5:
                if (now - self.hover_start).nanoseconds / 1e9 >= 10.0:
                    if self.waypoints:
                        self.wp_index = 0
                        self.wp_ok_since = None
                        self._set_waypoint(0)
                        self.stage = 'WAYPOINT'
                        self.get_logger().info(
                            f'[WAYPOINT] 悬停完成，前往航点 0/{len(self.waypoints)}：'
                            f'{self.waypoints[0]}')
                    else:
                        self._request_land('悬停达标（未配置航点）')
            else:
                # 没达标就重置计时，避免漂移期间误判
                self.hover_start = now

        elif self.stage == 'WAYPOINT':
            err = self._waypoint_error()
            if err < WP_TOL:
                if self.wp_ok_since is None:
                    self.wp_ok_since = now
                elif (now - self.wp_ok_since).nanoseconds / 1e9 >= WP_HOLD_SECONDS:
                    wx, wy, wz = self.waypoints[self.wp_index]
                    self.get_logger().info(
                        f'[WAYPOINT] 到达航点 {self.wp_index}/{len(self.waypoints)}：'
                        f'({wx:.2f}, {wy:.2f}, {wz:.2f})，误差 {err:.2f} m')
                    self.wp_index += 1
                    self.wp_ok_since = None
                    if self.wp_index >= len(self.waypoints):
                        self._request_land('全部航点完成')
                    else:
                        self._set_waypoint(self.wp_index)
                        self.get_logger().info(
                            f'[WAYPOINT] 前往航点 {self.wp_index}/{len(self.waypoints)}：'
                            f'{self.waypoints[self.wp_index]}')
            else:
                # 离开容差就清零，避免过渡途中误判到达
                self.wp_ok_since = None

        elif self.stage == 'LAND':
            if self.mode_future is not None and self.mode_future.done():
                self.get_logger().info('[DONE] 已切 AUTO.LAND')
                self.stage = 'DONE'


def main(args=None):
    rclpy.init(args=args)
    node = OffboardDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()