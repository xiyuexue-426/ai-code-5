#!/usr/bin/env python3
"""完整任务：起飞 -> 按航点搜索红色降落板 -> 对准 -> 下降 -> 降落 -> 记录结果。

流程：INIT -> PREHEAT -> OFFBOARD -> ARM -> TAKEOFF -> SEARCH -> ALIGN -> DESCEND
      -> LAND -> DONE
依赖：gz_image_bridge + target_detector（提供 /target/offset）+ MAVROS

目标定位：检测器给出目标在画面中的归一化偏移 (nx, ny)，结合当前高度、相机视场角
和机头朝向，换算成目标在 ENU 本地坐标系中的位置，并做指数平滑得到 target_est。
控制只用 target_est；参数 target_x/target_y（真值）只用于计算降落误差。

结果追加写入 result_file（CSV），每次任务一行。
"""
import csv
import math
import os
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PointStamped, PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool


# ===================== 在这里填写搜索航点 (x, y) =====================
# ENU 坐标，原点为起飞点，单位米。高度统一用 SEARCH_ALT。
# 3 m 高度下画面约覆盖地面 7.0 m x 5.3 m，航点间距 4 m 左右即可无遗漏。
SEARCH_WAYPOINTS = [
    (4.0, 0.0),
    (10.0, 0.0),
    (10.0, 6.0),
    (6.0, 6.0),
    (0.0, 6.0),
    (0.0, 0.0),
]
SEARCH_ALT = 3.0
# ====================================================================

WP_TOL = 0.5             # 航点到达判定（米）
WP_HOLD_SECONDS = 1.0
CONFIRM_FRAMES = 5       # 连续检测到多少帧才确认发现目标
DET_GAP = 0.3            # 两次检测间隔超过该值（秒）就视为中断
ALIGN_TOL = 0.15         # 对准判定：水平误差（米）
ALIGN_HOLD_SECONDS = 2.0
DESCENT_RATE = 0.3       # 下降速度（米/秒）
LAND_SWITCH_ALT = 0.6    # 低于该高度切 AUTO.LAND（相机太近会看不全目标）
LOST_PAUSE = 1.0         # 下降中丢失目标超过该时间就暂停下降
LOST_GIVE_UP = 8.0       # 丢失超过该时间就直接在估计位置降落
EST_ALPHA = 0.3          # 目标位置指数平滑系数
MAX_TILT_DEG = 10.0      # 机体倾斜超过该角度时不更新目标位置（倾斜会带来误差）
MAX_EST_JUMP = 3.0       # 单次测量与估计相差超过该值（米）视为误检，丢弃

# 相机参数（PX4 mono_cam 模型：horizontal_fov 1.74 rad，1280x960）
HFOV = 1.74
ASPECT = 960.0 / 1280.0
TAN_H = math.tan(HFOV / 2.0)
TAN_V = TAN_H * ASPECT


def secs(dt):
    return dt.nanoseconds / 1e9


def quat_yaw_tilt(q):
    """返回 (yaw 弧度, 倾斜角 度)。yaw 为 ENU 下机头朝向。"""
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    cos_tilt = max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))
    return yaw, math.degrees(math.acos(cos_tilt))


class DroneMission(Node):
    def __init__(self):
        super().__init__('drone_mission')
        # 真值只用于评估，不参与控制
        self.declare_parameter('target_x', float('nan'))
        self.declare_parameter('target_y', float('nan'))
        self.declare_parameter('success_radius', 0.5)
        self.declare_parameter('result_file', '~/homework4/drone_ws/results/missions.csv')
        self.target_true = (self.get_parameter('target_x').value,
                            self.get_parameter('target_y').value)
        self.success_radius = self.get_parameter('success_radius').value
        self.result_file = os.path.expanduser(self.get_parameter('result_file').value)

        self.stage = 'INIT'
        self.finished = False
        self.state = None
        self.pose = None
        self.setpoint = PoseStamped()
        self.mode_future = None
        self.arm_future = None
        self.t_stage = None          # 进入当前阶段的时刻
        self.t_mission = None        # 解锁时刻
        self.t_search = None         # 开始搜索时刻
        self.t_found = None          # 确认发现目标时刻
        self.last_loop = None
        self.wp_index = 0
        self.wp_ok_since = None
        self.wp_errors = []          # 每个搜索航点的到达误差
        self.ok_since = None         # 对准达标起始时刻
        # 目标检测
        self.target_est = None       # 平滑后的目标位置 (x, y)
        self.det_streak = 0
        self.last_det = None         # 最近一次有效检测的时刻
        self.det_count = 0
        self.land_reason = ''

        best_effort = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
        self.create_subscription(State, '/state', self.cb_state, 10)
        self.create_subscription(PoseStamped, '/local_position/pose', self.cb_pose, best_effort)
        self.create_subscription(PointStamped, '/target/offset', self.cb_target, 10)
        self.pub = self.create_publisher(PoseStamped, '/setpoint_position/local', 10)
        self.mode_cli = self.create_client(SetMode, '/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/cmd/arming')
        self.timer = self.create_timer(0.05, self.loop)
        self.get_logger().info(f'drone_mission started，目标真值（仅评估用）: {self.target_true}')

    # ---------------- 回调 ----------------
    def cb_state(self, msg):
        self.state = msg

    def cb_pose(self, msg):
        self.pose = msg

    def cb_target(self, msg):
        """把画面偏移换算成目标在本地 ENU 坐标中的位置，并平滑。"""
        if self.pose is None:
            return
        now = self.get_clock().now()
        if self.last_det is not None and secs(now - self.last_det) > DET_GAP:
            self.det_streak = 0
        if self.det_streak == 0 and self.t_found is None:
            self.target_est = None  # 确认目标之前，检测一旦中断就重新估计
        p = self.pose.pose.position
        yaw, tilt = quat_yaw_tilt(self.pose.pose.orientation)
        if tilt > MAX_TILT_DEG or p.z < 0.3:
            return
        # 相机朝正下方：画面上方 = 机头方向，画面右方 = 机体右方
        right = msg.point.x * p.z * TAN_H
        fwd = -msg.point.y * p.z * TAN_V
        left = -right
        mx = p.x + math.cos(yaw) * fwd - math.sin(yaw) * left
        my = p.y + math.sin(yaw) * fwd + math.cos(yaw) * left

        if self.target_est is None:
            self.target_est = (mx, my)
        else:
            ex, ey = self.target_est
            if math.hypot(mx - ex, my - ey) > MAX_EST_JUMP:
                return  # 与已有估计差太远，当作误检
            self.target_est = (ex + EST_ALPHA * (mx - ex), ey + EST_ALPHA * (my - ey))
        self.det_streak += 1
        self.det_count += 1
        self.last_det = now

    # ---------------- 工具 ----------------
    def set_stage(self, stage, msg):
        self.stage = stage
        self.t_stage = self.get_clock().now()
        self.get_logger().info(f'[{stage}] {msg}')

    def set_xyz(self, x, y, z):
        self.setpoint.pose.position.x = float(x)
        self.setpoint.pose.position.y = float(y)
        self.setpoint.pose.position.z = float(z)

    def horiz_err(self, x, y):
        p = self.pose.pose.position
        return math.hypot(p.x - x, p.y - y)

    def target_recent(self, now, limit):
        return self.last_det is not None and secs(now - self.last_det) <= limit

    def request_land(self, reason):
        self.land_reason = reason
        self.mode_future = self.mode_cli.call_async(SetMode.Request(custom_mode='AUTO.LAND'))
        self.set_stage('LAND', f'{reason}，切换 AUTO.LAND')

    # ---------------- 主循环 20 Hz ----------------
    def loop(self):
        now = self.get_clock().now()
        dt = 0.05 if self.last_loop is None else min(0.2, secs(now - self.last_loop))
        self.last_loop = now

        if self.stage == 'INIT':
            if self.state is None or self.pose is None or not self.state.connected:
                return
            p = self.pose.pose.position
            self.home = (p.x, p.y)
            self.setpoint.pose.orientation = self.pose.pose.orientation  # 保持当前机头朝向
            self.set_xyz(p.x, p.y, p.z + 1.0)
            self.set_stage('PREHEAT', '开始预热发送 setpoint')

        # 之后每一拍都发 setpoint，不能中断，否则 PX4 会退出 OFFBOARD
        self.setpoint.header.stamp = now.to_msg()
        self.pub.publish(self.setpoint)

        if self.stage == 'PREHEAT':
            if secs(now - self.t_stage) >= 2.0:
                self.mode_future = self.mode_cli.call_async(SetMode.Request(custom_mode='OFFBOARD'))
                self.set_stage('OFFBOARD', '请求切换 OFFBOARD')

        elif self.stage == 'OFFBOARD':
            if self.mode_future.done():
                if self.mode_future.result().mode_sent:
                    self.arm_future = self.arm_cli.call_async(CommandBool.Request(value=True))
                    self.set_stage('ARM', '请求解锁')
                else:
                    self.get_logger().warn('OFFBOARD 切换失败，重试')
                    self.mode_future = self.mode_cli.call_async(
                        SetMode.Request(custom_mode='OFFBOARD'))

        elif self.stage == 'ARM':
            if self.arm_future.done():
                if self.arm_future.result().success:
                    self.t_mission = now
                    hx, hy = self.home
                    self.set_xyz(hx, hy, SEARCH_ALT)
                    self.set_stage('TAKEOFF', f'已解锁，爬升到 {SEARCH_ALT} m')
                else:
                    self.get_logger().warn('解锁失败，重试')
                    self.arm_future = self.arm_cli.call_async(CommandBool.Request(value=True))

        elif self.stage == 'TAKEOFF':
            if abs(self.pose.pose.position.z - SEARCH_ALT) < 0.3:
                self.wp_index = 0
                self.wp_ok_since = None
                self.t_search = now
                self.set_xyz(*SEARCH_WAYPOINTS[0], SEARCH_ALT)
                self.set_stage('SEARCH', f'开始搜索，前往航点 0：{SEARCH_WAYPOINTS[0]}')

        elif self.stage == 'SEARCH':
            self.step_search(now)
        elif self.stage == 'ALIGN':
            self.step_align(now)
        elif self.stage == 'DESCEND':
            self.step_descend(now, dt)
        elif self.stage == 'LAND':
            self.step_land(now)

    # ---------------- 各阶段 ----------------
    def step_search(self, now):
        if self.det_streak >= CONFIRM_FRAMES and self.target_recent(now, DET_GAP):
            self.t_found = now
            tx, ty = self.target_est
            self.set_xyz(tx, ty, SEARCH_ALT)
            self.set_stage('ALIGN', f'发现目标，用时 {secs(now - self.t_search):.1f} s，'
                                    f'估计位置 ({tx:.2f}, {ty:.2f})，飞到其上方')
            return
        wx, wy = SEARCH_WAYPOINTS[self.wp_index]
        p = self.pose.pose.position
        err = math.sqrt((p.x - wx) ** 2 + (p.y - wy) ** 2 + (p.z - SEARCH_ALT) ** 2)
        if err >= WP_TOL:
            self.wp_ok_since = None
            return
        if self.wp_ok_since is None:
            self.wp_ok_since = now
            return
        if secs(now - self.wp_ok_since) < WP_HOLD_SECONDS:
            return
        self.wp_errors.append(err)
        self.get_logger().info(f'[SEARCH] 到达航点 {self.wp_index}：({wx:.2f}, {wy:.2f})，'
                               f'误差 {err:.2f} m')
        self.wp_index += 1
        self.wp_ok_since = None
        if self.wp_index >= len(SEARCH_WAYPOINTS):
            self.request_land('搜索完所有航点仍未发现目标')
        else:
            self.set_xyz(*SEARCH_WAYPOINTS[self.wp_index], SEARCH_ALT)
            self.get_logger().info(
                f'[SEARCH] 前往航点 {self.wp_index}：{SEARCH_WAYPOINTS[self.wp_index]}')

    def step_align(self, now):
        tx, ty = self.target_est
        self.set_xyz(tx, ty, SEARCH_ALT)
        if self.horiz_err(tx, ty) < ALIGN_TOL and self.target_recent(now, LOST_PAUSE):
            if self.ok_since is None:
                self.ok_since = now
            elif secs(now - self.ok_since) >= ALIGN_HOLD_SECONDS:
                self.set_stage('DESCEND', f'已对准 ({tx:.2f}, {ty:.2f})，开始下降')
        else:
            self.ok_since = None
        if not self.target_recent(now, LOST_GIVE_UP):
            self.request_land('对准阶段目标丢失过久，在估计位置降落')

    def step_descend(self, now, dt):
        tx, ty = self.target_est
        z_sp = self.setpoint.pose.position.z
        # 只有目标还看得到、且水平误差不大时才继续下降，否则原地等待
        if self.target_recent(now, LOST_PAUSE) and self.horiz_err(tx, ty) < 2 * ALIGN_TOL:
            z_sp = max(LAND_SWITCH_ALT - 0.2, z_sp - DESCENT_RATE * dt)
        self.set_xyz(tx, ty, z_sp)
        if self.pose.pose.position.z <= LAND_SWITCH_ALT:
            self.request_land(f'已降到 {LAND_SWITCH_ALT} m')
        elif not self.target_recent(now, LOST_GIVE_UP):
            self.request_land('下降阶段目标丢失过久，在估计位置降落')

    def step_land(self, now):
        # 等 PX4 着陆并自动上锁，再记录最终位置
        landed = self.state is not None and not self.state.armed
        if not landed and secs(now - self.t_stage) < 60.0:
            return
        self.write_result(now, landed)
        self.set_stage('DONE', '任务结束' if landed else '等待上锁超时，强制结束')
        self.finished = True

    def write_result(self, now, landed):
        p = self.pose.pose.position
        tx_true, ty_true = self.target_true
        has_truth = not (math.isnan(tx_true) or math.isnan(ty_true))
        found = self.t_found is not None
        est = self.target_est if found else (float('nan'), float('nan'))
        land_err = math.hypot(p.x - tx_true, p.y - ty_true) if has_truth else float('nan')
        est_err = math.hypot(est[0] - tx_true, est[1] - ty_true) if has_truth else float('nan')
        success = found and landed and land_err <= self.success_radius

        row = {
            'time': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
            'found': int(found),
            'landed': int(landed),
            'success': int(success),
            'search_time_s': round(secs(self.t_found - self.t_search), 2) if found else '',
            'total_time_s': round(secs(now - self.t_mission), 2),
            'wp_err_mean_m': round(sum(self.wp_errors) / len(self.wp_errors), 3)
                             if self.wp_errors else '',
            'target_true_x': tx_true, 'target_true_y': ty_true,
            'target_est_x': round(est[0], 3), 'target_est_y': round(est[1], 3),
            'est_err_m': round(est_err, 3),
            'land_x': round(p.x, 3), 'land_y': round(p.y, 3),
            'land_err_m': round(land_err, 3),
            'detections': self.det_count,
            'land_reason': self.land_reason,
        }
        os.makedirs(os.path.dirname(self.result_file), exist_ok=True)
        new_file = not os.path.exists(self.result_file)
        with open(self.result_file, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(row.keys()))
            if new_file:
                w.writeheader()
            w.writerow(row)

        log = self.get_logger().info
        log('[RESULT] ==============================')
        log(f'[RESULT] 发现目标: {found}  着陆: {landed}  成功: {success}')
        log(f'[RESULT] 目标估计 ({est[0]:.2f}, {est[1]:.2f})  真值 ({tx_true}, {ty_true})  '
            f'估计误差 {est_err:.2f} m')
        log(f'[RESULT] 落点 ({p.x:.2f}, {p.y:.2f})  降落误差 {land_err:.2f} m')
        log(f'[RESULT] 已追加到 {self.result_file}')


def main(args=None):
    rclpy.init(args=args)
    node = DroneMission()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
