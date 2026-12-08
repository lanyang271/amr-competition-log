#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
小车运动控制脚本（可自行编辑）
================================

【单位】现在可以按「米」和「度」走，不用再算秒数：
     python3 motion.py forward 1m        # 前进 1 米
     python3 motion.py back 0.5m         # 后退 0.5 米
     python3 motion.py left 90deg        # 原地左转 90 度
     python3 motion.py right 45deg       # 原地右转 45 度

     老写法（按秒）仍然可用：
     python3 motion.py forward 2         # 前进 2 秒
     python3 motion.py left 1            # 左转 1 秒

【一次性连续动作】
     python3 motion.py --steps "forward 1m, left 90deg, forward 0.8m"

【测速度 / 标定】先跑一次，用卷尺量实际走了多远，再回填
     python3 motion.py calib             # 以默认速度走 3 秒
     python3 motion.py calib-set 0.93    # 刚量到实际走了 0.93 米

【停车】
     python3 motion.py stop              # 立即停车（cmd_vel 归零 + 四轮电机置零）
     python3 motion.py calib 0 ...

两种「按米走」的精度层级（脚本自动选，终端会打印用的哪种）：

  1) 里程计闭环（准）：订阅 /odom 的实测速度做积分。实测速度有效时用它，
     走到目标距离就停，不受电池电压/地面阻力影响。
  2) 时间换算（兜底）：/odom 没有可用速度反馈时，用「距离 ÷ 速度 ÷ 标定系数」
     换算成时间。精度取决于标定，跑几十次会漂。

  实测过：/odom 的 position 一直是 0（轮式位置里程计没工作），但**姿态
  （yaw）是正常更新的**。所以：
     - 转角度（deg）默认直接走 yaw 闭环，精度最好
     - 走距离（m）优先用 twist 积分，不可用时退回时间换算

安全说明：
  底盘前面有 cmd_vel_watchdog（看门狗）安全层：
    - 超过 0.4 秒收不到新指令 → 自动下发零速
    - 线速度硬上限 0.5 m/s，角速度硬上限 1.0 rad/s

  但实测发现一个关键问题：把 /cmd_vel 置零后，twist_subscriber 并不会把
  零速真正下发给电机，车会保持最后一次非零速度继续动（"显示已停车但还在走"）。
  所以本脚本停车时做两层：
    1) /cmd_vel 持续零速（让安全层状态正确）
    2) 直接调用 /<轮子>_motor_command 把四个电机置 0（这一步才真停）
  紧急停车可单独跑：python3 /home/pi/hard_stop.py

  但软件保险不是万能的：真机测试必须有人在场，手能碰到硬件急停/断电开关。

必须用 root 运行（底层是 root 启动的，DDS 跨用户看不到 /cmd_vel）：
  sudo -E env "PATH=$PATH" "PYTHONPATH=$PYTHONPATH" AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH \
    LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib:$LD_LIBRARY_PATH \
    python3 /home/pi/motion.py forward 1m
"""

import sys
import os
import json
import math
import time
import argparse

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

# 电机直控服务（真正能让车停下来的通道，见 hard_stop_wheels 说明）
try:
    from robot_interfaces.srv import OutputCommand
    MOTOR_SRV_OK = True
except ImportError:
    OutputCommand = None
    MOTOR_SRV_OK = False

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']

# ======================== 在这里编辑动作 ========================
# 每项 = (前进速度 m/s, 转向角速度 rad/s, 时长或距离)
#   时长写成秒数（float）= 走多少秒；写成字符串 "1m" = 走多少米；"90deg" = 转多少度
#   前进/后退：x > 0 前进，x < 0 后退
#   左/右转  ：z > 0 左转，z < 0 右转
#   停车     ：x = 0, z = 0
MOVES = [
    (0.12, 0.0, '1m'),        # 前进 1 米
    (0.0, 0.0, 1.0),          # 停 1 秒
    (0.0, 0.25, '90deg'),     # 原地左转 90 度
    (0.0, 0.0, 1.0),          # 停
    (0.0, -0.25, '90deg'),    # 原地右转 90 度
    (0.0, 0.0, 1.0),          # 停
    (-0.12, 0.0, '1m'),       # 后退 1 米
    (0.0, 0.0, 0.5),          # 停
]
# ================================================================

# 默认速度（改这里调整命令行模式的速度）
# 注意：底盘参数里有 Vx/W_DEAD_ZONE = 0.1，指令低于 0.1 可能被当 0 丢掉，
#       所以线速度不要低于 0.10。这里刻意放慢到 0.12（适合近距离调试），
#       需要快一点就命令行加 --speed 0.15 / --turn 0.30，不要直接改死。
DEFAULT_SPEED = 0.12   # m/s，前进/后退（慢速起步，安全优先）
DEFAULT_TURN = 0.25    # rad/s，转向（约 14°/s，转 90° 要 6 秒）

RATE = 20.0            # 指令发布频率 Hz
ZERO_HOLD = 1.5        # 秒，动作结束后持续发零速的时间（不要改小）

# 安全层硬上限（超过会被看门狗钳制，这里提前挡掉）
MAX_LINEAR = 0.50
MAX_ANGULAR = 1.00

# 速度标定文件：实际速度 = 指令速度 × speed_calib
CALIB_FILE = '/home/pi/calib.json'
DEFAULT_SPEED_CALIB = 1.00

# 里程计有效判定阈值（跑 0.5 秒后检查）
ODOM_DIST_MIN = 0.02   # m，0.5 秒内位移超过这么多才算 position 可用
ODOM_SPEED_MIN = 0.01  # m/s，实测速度绝对值超过这么多才算 twist 可用
YAW_MIN = 0.02         # rad，0.5 秒内转过的角度超过这么多才算 yaw 可用


class Mover(Node):
    def __init__(self):
        super().__init__('motion_script')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.srv_clients = {}
        if MOTOR_SRV_OK:
            for w in WHEELS:
                self.srv_clients[w] = self.create_client(
                    OutputCommand, f'/{w}_motor_command')

        # ---------------- 里程计反馈 ----------------
        self.odom_seen = False
        self.odom_v = 0.0            # /odom 报告的实测线速度
        self.dist_pose = 0.0         # pose 差分累计位移（m）
        self.dist_twist = 0.0        # twist 积分累计位移（m，带符号）
        self.yaw_acc = 0.0           # yaw 累计转角（rad，带符号）
        self._last_p = None
        self._last_yaw = None
        self._last_odom_t = None
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)

    # ---------- 里程计回调 ----------
    def _odom_cb(self, msg):
        self.odom_seen = True
        now = time.monotonic()

        # 1) pose 差分（实测 position 恒 0 时这个一直是 0，会自动被弃用）
        p = msg.pose.pose.position
        if self._last_p is not None:
            self.dist_pose += math.hypot(p.x - self._last_p[0],
                                         p.y - self._last_p[1])
        self._last_p = (p.x, p.y, p.z)

        # 2) yaw 差分（姿态是可靠的，转向闭环用它）
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self._last_yaw is not None:
            d = yaw - self._last_yaw
            # 归一到 [-pi, pi]，避免 ±180° 跳变把累计角度算飞
            while d > math.pi:
                d -= 2.0 * math.pi
            while d < -math.pi:
                d += 2.0 * math.pi
            self.yaw_acc += d
        self._last_yaw = yaw

        # 3) twist 积分（底盘回报的实测速度）
        self.odom_v = msg.twist.twist.linear.x
        if self._last_odom_t is not None:
            dt = min(now - self._last_odom_t, 0.2)   # 卡顿时不让单帧吃掉太多
            self.dist_twist += self.odom_v * dt
        self._last_odom_t = now

    def reset_odom(self):
        self.dist_pose = 0.0
        self.dist_twist = 0.0
        self.yaw_acc = 0.0
        self._last_p = None
        self._last_yaw = None
        self._last_odom_t = None

    # ---------- 指令 ----------
    def send(self, vx, vz):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(vz)
        self.cmd_pub.publish(t)

    def stop(self, frames=8):
        """补发零速（短促）：必须配合 spin，否则消息可能发不出去（老版本踩过的坑）"""
        for _ in range(frames):
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

    def hold_zero(self, seconds=None):
        """
        持续发零速一段时间。
        单发几帧零速不够保险（实测出现过底盘仍继续走），
        这里保持一段时间的连续零速，给底盘足够的处理时间。
        """
        if seconds is None:
            seconds = ZERO_HOLD
        period = 1.0 / RATE
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=period)

    def hard_stop_wheels(self, rounds=2):
        """
        直接把四个轮子电机的目标速度置 0（绕过 /cmd_vel 链路）。

        为什么必须这么做：
          实测发现 /cmd_vel 发零速时，twist_subscriber 并不会把零速下发给电机
          （它既没有发布者也没有服务客户端，零速疑似被内部死区丢弃）。
          结果就是：终端显示"已停车"，电机却保持最后一次非零速度继续转。
          只有直接调用 /<轮子>_motor_command 把 val 置 0，轮子才会真正停下。
        """
        if not MOTOR_SRV_OK:
            self.get_logger().error(
                'robot_interfaces 未导入，无法硬停车；请确认已 source /opt/ros/humble/setup.bash')
            return False

        avail = []
        for w, cli in self.srv_clients.items():
            if cli.wait_for_service(timeout_sec=1.5):
                avail.append((w, cli))
            else:
                self.get_logger().warn(f'/{w}_motor_command 不可用')
        if not avail:
            self.get_logger().error('四个电机命令服务都不可用，无法硬停车')
            return False

        ok_all = True
        for i in range(rounds):
            for w, cli in avail:
                req = OutputCommand.Request()
                req.val = 0.0
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
                res = fut.result()
                if i == 0:
                    ok = bool(res.success) if res is not None else False
                    if not ok:
                        ok_all = False
                        self.get_logger().warn(f'{w} 电机置零返回失败')
            rclpy.spin_once(self, timeout_sec=0.05)
        return ok_all

    def full_stop(self, seconds=None):
        """
        完整停车（两层）：
          1) 持续发 /cmd_vel 零速 —— 让安全层状态正确，/cmd_vel_safe 归零
          2) 直接给四个电机下 0   —— 这一步才真正让轮子停
        """
        self.hold_zero(seconds)
        self.hard_stop_wheels()

    # ================= 按时间走（老逻辑） =================
    def run_segment(self, vx, vz, dur, label='', stop_after=True):
        """持续发布 (vx, vz) 共 dur 秒，用单调时钟计时保证时长准确"""
        period = 1.0 / RATE
        start = time.monotonic()
        while time.monotonic() - start < dur:
            self.send(vx, vz)
            rclpy.spin_once(node=self, timeout_sec=period)
        if stop_after:
            self.full_stop()
        if label:
            tail = '，已停车（电机已置零）' if stop_after else '（接下一段）'
            self.get_logger().info(f'{label} 完成 ({dur:.2f}s){tail}')

    # ================= 按距离走（新） =================
    def run_distance(self, vx, dist, label='', stop_after=True):
        """
        走 dist 米（vx 的正负决定前进/后退）。

        先用 0.5 秒探测 /odom：
          - twist 实测速度有效 → 用速度积分闭环
          - 否则 → 用「距离 ÷ (速度×标定系数)」换算成时间
        另外加一个硬超时兜底：预计时间的 2.5 倍还没到，强制停车，
        避免里程计失效时车一直往墙里顶。
        """
        target = abs(dist)
        speed = abs(vx)
        calib = load_calib()
        t_est = target / max(speed * calib, 1e-3)

        period = 1.0 / RATE
        self.reset_odom()
        start = time.monotonic()
        probe_until = start + 0.5
        deadline = start + t_est * 2.5 + 3.0

        mode = None          # 'odom' 或 'time'
        walked = 0.0
        while True:
            self.send(vx, 0.0)
            rclpy.spin_once(self, timeout_sec=period)
            now = time.monotonic()

            if mode is None and now >= probe_until:
                if abs(self.dist_twist) > ODOM_DIST_MIN:
                    mode = 'odom'
                    self.get_logger().info(
                        f'里程计闭环：实测速度 {self.odom_v:+.3f} m/s，按积分走 {target:.2f} m')
                else:
                    mode = 'time'
                    self.get_logger().warn(
                        f'/odom 无有效速度反馈（dist={abs(self.dist_twist):.3f}m），'
                        f'改用时间换算：{t_est:.2f}s 走 {target:.2f}m（标定系数 {calib:.2f}）')

            if mode == 'odom':
                walked = abs(self.dist_twist)
                done = walked >= target
            elif mode == 'time':
                walked = (now - start) * speed * calib
                done = walked >= target
            else:
                done = False

            if done:
                break
            if now >= deadline:
                self.get_logger().error(
                    f'超时兜底触发（已走约 {walked:.2f}m / 目标 {target:.2f}m），强制停车')
                break

        if stop_after:
            self.full_stop()

        real = abs(self.dist_twist) if mode == 'odom' else walked
        self.get_logger().info(
            f'{label} 目标 {target:.2f}m，实际约 {real:.2f}m，用时 {now - start:.2f}s'
            f'{"，已停车（电机已置零）" if stop_after else "（接下一段）"}')

    # ================= 按角度转（新） =================
    def run_angle(self, vz, deg, label='', stop_after=True):
        """
        原地转 deg 度（vz > 0 左转，vz < 0 右转）。

        /odom 的姿态（yaw）是正常更新的，所以这里做真正的角度闭环：
        转过目标角度就停，不会因为电压高低而转过头。
        yaw 无效时才退回「角度 ÷ 角速度」的时间换算。
        """
        target = math.radians(abs(deg))
        w = abs(vz)
        t_est = target / max(w, 1e-3)

        period = 1.0 / RATE
        self.reset_odom()
        start = time.monotonic()
        probe_until = start + 0.5
        deadline = start + t_est * 2.5 + 3.0

        mode = None
        turned = 0.0
        while True:
            self.send(0.0, vz)
            rclpy.spin_once(self, timeout_sec=period)
            now = time.monotonic()

            if mode is None and now >= probe_until:
                if abs(self.yaw_acc) > YAW_MIN:
                    mode = 'yaw'
                    self.get_logger().info(f'角度闭环：/odom 姿态可用，转 {deg:.1f}°')
                else:
                    mode = 'time'
                    self.get_logger().warn(
                        f'/odom 姿态无效（累计 {math.degrees(abs(self.yaw_acc)):.1f}°），'
                        f'改用时间换算：{t_est:.2f}s 转 {deg:.1f}°')

            if mode == 'yaw':
                turned = math.degrees(abs(self.yaw_acc))
                done = math.radians(turned) >= target
            elif mode == 'time':
                turned = math.degrees((now - start) * w)
                done = math.radians(turned) >= target
            else:
                done = False

            if done:
                break
            if now >= deadline:
                self.get_logger().error(
                    f'超时兜底触发（已转约 {turned:.1f}° / 目标 {deg:.1f}°），强制停车')
                break

        if stop_after:
            self.full_stop()

        self.get_logger().info(
            f'{label} 目标 {deg:.1f}°，实际约 {turned:.1f}°，用时 {now - start:.2f}s'
            f'{"，已停车（电机已置零）" if stop_after else "（接下一段）"}')

    # ================= 连续动作 =================
    def run_steps(self, text):
        """
        连续动作：一句话写完一整套，中间不停车，只在最后停一次。

        格式（逗号分隔，也可用分号）：
            "forward 1m, back 0.5m, left 90deg, right 45deg"
            "forward 2, left 1"              # 老写法：按秒
            "forward 1 0.15"                 # 每段可再跟一个速度值
        支持的动作：forward / back / left / right / stop
        stop 段 = 原地停多少秒（不停电机，只发零速等待）
        """
        plan = []
        for part in text.replace(';', ',').split(','):
            part = part.strip()
            if not part:
                continue
            toks = part.split()
            act = toks[0].lower()
            try:
                kind, amount = parse_amount(toks[1]) if len(toks) > 1 else ('time', 2.0)
                spd = float(toks[2]) if len(toks) > 2 else None
            except ValueError:
                raise ValueError(f'第 "{part}" 段参数不是数字')

            if act == 'stop':
                plan.append(('time', 0.0, 0.0, amount, '停止'))
                continue

            v = spd if spd is not None else (DEFAULT_SPEED if act in ('forward', 'back')
                                             else DEFAULT_TURN)
            if act == 'forward':
                plan.append((kind, v, 0.0, amount, '前进'))
            elif act == 'back':
                plan.append((kind, -v, 0.0, amount, '后退'))
            elif act == 'left':
                plan.append((kind, 0.0, v, amount, '左转'))
            elif act == 'right':
                plan.append((kind, 0.0, -v, amount, '右转'))
            else:
                raise ValueError(f'未知动作 "{act}"，可用 forward/back/left/right/stop')

        if not plan:
            self.get_logger().error('连续动作列表为空')
            return

        self.get_logger().info(f'连续动作共 {len(plan)} 段：{text}')
        for i, (kind, vx, vz, amount, name) in enumerate(plan, 1):
            vx = clamp(vx, -MAX_LINEAR, MAX_LINEAR)
            vz = clamp(vz, -MAX_ANGULAR, MAX_ANGULAR)
            last = (i == len(plan))
            unit = {'time': 's', 'dist': 'm', 'angle': '°'}[kind]
            self.get_logger().info(
                f'[{i}/{len(plan)}] {name} x={vx:.2f} z={vz:.2f} {amount:.2f}{unit}')
            if kind == 'dist':
                self.run_distance(vx, amount, name, stop_after=last)
            elif kind == 'angle':
                self.run_angle(vz, amount, name, stop_after=last)
            else:
                self.run_segment(vx, vz, float(amount), name, stop_after=last)
        self.get_logger().info('连续动作执行完毕，已停车')

    # ================= 标定 =================
    def do_calib(self, seconds, speed):
        """以 speed 走 seconds 秒，供用户量实际距离"""
        self.get_logger().info(
            f'标定：以 {speed:.2f} m/s 前进 {seconds:.1f} 秒，理论应走 '
            f'{speed * seconds:.3f} m（标定系数 {load_calib():.2f}）')
        self.get_logger().info('请用卷尺量车轮实际走过的距离（从起点到终点）')
        self.run_segment(speed, 0.0, seconds, '标定段')
        save_calib(last_seconds=seconds, last_speed=speed)
        self.get_logger().info(
            '量完后执行： python3 /home/pi/motion.py calib-set <实际米数>')


# ======================== 工具函数 ========================
def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def parse_amount(tok):
    """
    解析「多少」这个参数，返回 (kind, value)：
        "2"      -> ('time', 2.0)      秒
        "1m"     -> ('dist', 1.0)      米
        "90deg"  -> ('angle', 90.0)    度（也支持 90°）
    """
    s = str(tok).strip().lower().replace('°', 'deg')
    try:
        if s.endswith('deg'):
            return ('angle', float(s[:-3]))
        if s.endswith('m'):
            return ('dist', float(s[:-1]))
        if s.endswith('s'):
            return ('time', float(s[:-1]))
        return ('time', float(s))
    except ValueError:
        raise ValueError(f'无法解析 "{tok}"，请写成 2 / 1m / 90deg')


def load_calib():
    try:
        with open(CALIB_FILE) as f:
            return float(json.load(f).get('speed_calib', DEFAULT_SPEED_CALIB))
    except Exception:      # noqa: BLE001
        return DEFAULT_SPEED_CALIB


def save_calib(speed_calib=None, last_seconds=None, last_speed=None):
    data = {}
    try:
        with open(CALIB_FILE) as f:
            data = json.load(f)
    except Exception:      # noqa: BLE001
        data = {}
    if speed_calib is not None:
        data['speed_calib'] = float(speed_calib)
    if last_seconds is not None:
        data['last_seconds'] = float(last_seconds)
    if last_speed is not None:
        data['last_speed'] = float(last_speed)
    try:
        with open(CALIB_FILE, 'w') as f:
            json.dump(data, f, indent=2)
        return True
    except Exception as e:  # noqa: BLE001
        print('标定文件写入失败：', e)
        return False


def main():
    parser = argparse.ArgumentParser(add_help=True, description='小车运动控制')
    parser.add_argument('action', nargs='?', default='seq',
                        help='seq|forward|back|left|right|stop|calib|calib-set')
    parser.add_argument('amount', nargs='?', default='2',
                        help='多少：2=秒，1m=米，90deg=度（默认 2 秒）')
    parser.add_argument('extra', nargs='?', default=None,
                        help='calib 用的速度 / calib-set 用的秒数')
    parser.add_argument('--speed', type=float, default=None,
                        help='覆盖线速度 m/s（默认 %.2f）' % DEFAULT_SPEED)
    parser.add_argument('--turn', type=float, default=None,
                        help='覆盖角速度 rad/s（默认 %.2f）' % DEFAULT_TURN)
    parser.add_argument('--steps', default=None,
                        help='连续动作，如 "forward 1m, left 90deg"（中间不停车）')
    args = parser.parse_args()

    action = args.action.lower()
    spd = clamp(args.speed if args.speed is not None else DEFAULT_SPEED, 0.0, MAX_LINEAR)
    trn = clamp(args.turn if args.turn is not None else DEFAULT_TURN, 0.0, MAX_ANGULAR)

    rclpy.init()
    node = Mover()

    try:
        # ---- 标定 ----
        if action == 'calib':
            secs = float(args.amount) if args.amount else 3.0
            v = float(args.extra) if args.extra else spd
            node.do_calib(secs, clamp(v, 0.05, MAX_LINEAR))
            return
        if action == 'calib-set':
            dist = float(args.amount)
            secs = float(args.extra) if args.extra else None
            data = {}
            try:
                with open(CALIB_FILE) as f:
                    data = json.load(f)
            except Exception:  # noqa: BLE001
                pass
            if secs is None:
                secs = float(data.get('last_seconds', 3.0))
                v = float(data.get('last_speed', DEFAULT_SPEED))
            else:
                v = spd
            k = dist / max(v * secs, 1e-6)
            save_calib(speed_calib=k)
            node.get_logger().warn(
                f'标定完成：{v:.2f} m/s × {secs:.1f}s 实走 {dist:.3f} m → '
                f'系数 {k:.3f}（已写入 {CALIB_FILE}）')
            return

        # ---- 连续动作 ----
        if args.steps:
            node.run_steps(args.steps)
            return

        # ---- 停车 ----
        if action == 'stop':
            node.full_stop(seconds=1.0)
            node.get_logger().warn('停车完成（cmd_vel 归零 + 四轮电机置零）')
            return

        # ---- 跑 MOVES 序列 ----
        if action == 'seq':
            node.get_logger().info(f'执行 MOVES 序列，共 {len(MOVES)} 段')
            for i, (vx, vz, amt) in enumerate(MOVES, 1):
                vx = clamp(vx, -MAX_LINEAR, MAX_LINEAR)
                vz = clamp(vz, -MAX_ANGULAR, MAX_ANGULAR)
                kind, val = parse_amount(amt) if isinstance(amt, str) else ('time', float(amt))
                last = (i == len(MOVES))
                node.get_logger().info(
                    f'[{i}/{len(MOVES)}] x={vx:.2f} z={vz:.2f} {val:.2f}{kind}')
                if kind == 'dist':
                    node.run_distance(vx, val, stop_after=last)
                elif kind == 'angle':
                    node.run_angle(vz, val, stop_after=last)
                else:
                    node.run_segment(vx, vz, val, stop_after=last)
                time.sleep(0.2)
            node.get_logger().info('序列执行完毕')
            return

        # ---- 单动作 ----
        if action not in ('forward', 'back', 'left', 'right'):
            node.get_logger().error(
                '未知动作 %s，可用: seq forward back left right stop calib calib-set' % action)
            return

        kind, val = parse_amount(args.amount)
        vx, vz = {
            'forward': (spd, 0.0),
            'back':    (-spd, 0.0),
            'left':    (0.0, trn),
            'right':   (0.0, -trn),
        }[action]

        unit = {'time': 's', 'dist': 'm', 'angle': '°'}[kind]
        node.get_logger().info(f'{action}: x={vx:.2f} z={vz:.2f} {val:.2f}{unit}')
        if kind == 'dist':
            node.run_distance(vx, val, label=action)
        elif kind == 'angle':
            node.run_angle(vz, val, label=action)
        else:
            node.run_segment(vx, vz, val, label=action)
        node.get_logger().info('动作完成，已停车')

    except KeyboardInterrupt:
        node.get_logger().warn('收到 Ctrl+C，立即停车')
    except ValueError as e:
        node.get_logger().error(str(e))
    finally:
        try:
            node.full_stop(seconds=2.0)   # 无论如何最后完整停车（含电机置零）
            node.get_logger().warn('FINAL STOP 已完成（电机已置零）')
        except Exception as e:        # noqa: BLE001
            print('停车补发异常：', e)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
