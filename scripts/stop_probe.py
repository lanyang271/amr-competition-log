#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
停车诊断探针（stop_probe.py）
=============================

目的：把「终端说停了、车还在转」变成一张数据表，直接看出断在哪一环。

它同时记录三条链：
  1) /cmd_vel        —— 我们发出去的指令
  2) /cmd_vel_safe   —— 看门狗转发给底盘的实际指令（应归零）
  3) /odom           —— 底盘回报的实测速度与位置（真停就是不动）

流程（默认，很小心的短动作）：
  A 静置 1.0 s          基线
  B 发 0.15 m/s 0.5 s   约 7.5 cm
  C 发 0       3.0 s    模拟「正常停车」
  D 发 0.15 m/s 0.5 s   再走一次
  E 四轮 motor_command 置 0 + /cmd_vel 0，3.0 s

判定：
  - C 阶段 odom 位移继续增长 → 零速链路无效（问题在 /cmd_vel → 电机）
  - E 阶段才停 → 必须靠四轮直控，停车逻辑要改为直控
  - C 阶段 odom 不增长 → 停车本身没问题，问题出在 motion.py 的退出路径

用法：
  sudo python3 /home/pi/stop_probe.py
  sudo python3 /home/pi/stop_probe.py --speed 0.15 --short   # 更短更小的动作

⚠️ 车会动（约 7.5 cm / 段）。请把车垫起让四轮悬空，或留 ≥0.5 m 空间，手边能碰急停。
"""

import sys
import time
import math
import argparse

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

try:
    from robot_interfaces.srv import OutputCommand
    MOTOR_SRV_OK = True
except ImportError:
    OutputCommand = None
    MOTOR_SRV_OK = False

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']
RATE = 20.0


class Probe(Node):
    def __init__(self):
        super().__init__('stop_probe')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.safe_vx = None          # /cmd_vel_safe 里的 linear.x
        self.safe_count = 0
        self.odom_vx = None          # /odom 回报的实测线速度
        self.odom_count = 0
        self.odom_pose = (0.0, 0.0, 0.0)
        self.create_subscription(Twist, '/cmd_vel_safe', self._safe_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.srv_clients = {}
        if MOTOR_SRV_OK:
            for w in WHEELS:
                self.srv_clients[w] = self.create_client(
                    OutputCommand, f'/{w}_motor_command')

    def _safe_cb(self, msg):
        self.safe_vx = msg.linear.x
        self.safe_count += 1

    def _odom_cb(self, msg):
        self.odom_vx = msg.twist.twist.linear.x
        self.odom_count += 1
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        self.odom_pose = (p.x, p.y, math.degrees(yaw))

    def send(self, vx):
        t = Twist()
        t.linear.x = float(vx)
        self.cmd_pub.publish(t)

    def spin_for(self, sec):
        rclpy.spin_once(self, timeout_sec=sec)

    # ---------- 一段动作 + 采样 ----------
    def phase(self, name, vx, dur, sample_every=0.25):
        print(f'\n--- {name}: 发 vx={vx:+.2f}，持续 {dur:.1f}s ---')
        print(f'{"t":>6} {"cmd":>7} {"safe":>7} {"odom_v":>8} '
              f'{"x":>8} {"y":>8} {"yaw°":>8}')
        period = 1.0 / RATE
        start = time.monotonic()
        next_sample = start
        while time.monotonic() - start < dur:
            self.send(vx)
            rclpy.spin_once(self, timeout_sec=period)
            now = time.monotonic()
            if now >= next_sample:
                x, y, yaw = self.odom_pose
                print(f'{now - start:6.2f} {vx:+7.2f} '
                      f'{self.safe_vx if self.safe_vx is not None else float("nan"):+7.2f} '
                      f'{self.odom_vx if self.odom_vx is not None else float("nan"):+8.3f} '
                      f'{x:+8.3f} {y:+8.3f} {yaw:+8.1f}')
                next_sample = now + sample_every

    def motor_zero(self):
        if not MOTOR_SRV_OK:
            print('robot_interfaces 未导入，跳过四轮直控')
            return
        for w, cli in self.srv_clients.items():
            if not cli.wait_for_service(timeout_sec=1.0):
                print(f'  /{w}_motor_command 不可用')
                continue
            req = OutputCommand.Request()
            req.val = 0.0
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
            res = fut.result()
            ok = bool(res.success) if res is not None else False
            print(f'  {w:12s} motor_command=0 → success={ok}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.15)
    ap.add_argument('--short', action='store_true', help='每个动作缩到 0.3s')
    args = ap.parse_args()

    move_dur = 0.3 if args.short else 0.5
    hold = 3.0

    rclpy.init()
    node = Probe()
    print('采集 1 秒，确认话题是否在线...')
    node.spin_for(1.0)
    print(f'/cmd_vel_safe 收到 {node.safe_count} 帧，/odom 收到 {node.odom_count} 帧')
    if node.safe_count == 0 and node.odom_count == 0:
        print('⚠️ 两个话题都没数据，先确认底层是否启动、DDS 环境是否一致')
        return

    start_x, start_y, start_yaw = node.odom_pose
    print(f'起点：x={start_x:+.3f} y={start_y:+.3f} yaw={start_yaw:+.1f}°')

    try:
        node.phase('A 静置基线', 0.0, 1.0)

        node.phase('B 给速度', args.speed, move_dur)
        x1, y1, _ = node.odom_pose
        node.phase('C 归零（看门狗 0.4s 后应发 0）', 0.0, hold)
        x2, y2, _ = node.odom_pose
        dist_c = math.hypot(x2 - x1, y2 - y1)
        print(f'\n>>> B 段走了 {math.hypot(x1 - start_x, y1 - start_y) * 100:.1f} cm')
        print(f'>>> C 段（归零后）又走了 {dist_c * 100:.1f} cm')

        node.phase('D 再给速度', args.speed, move_dur)
        x3, y3, _ = node.odom_pose
        node.phase('E 归零 + 四轮直控置 0', 0.0, 0.3)
        node.motor_zero()
        node.phase('F 四轮直控后再观察', 0.0, hold)
        x4, y4, _ = node.odom_pose
        dist_f = math.hypot(x4 - x3, y4 - y3)
        print(f'\n>>> E/F 段（四轮直控后）又走了 {dist_f * 100:.1f} cm')

        print('\n================ 结论 ================')
        if dist_c * 100 > 3:
            print(f'✗ 零速链路无效：/cmd_vel 归零后仍前进 {dist_c * 100:.1f} cm')
            if dist_f * 100 <= 3:
                print('✓ 但四轮 motor_command=0 有效 → 停车必须走四轮直控')
            else:
                print(f'✗ 四轮直控后仍在动 {dist_f * 100:.1f} cm → 需要查电机使能/PWM 通道')
        else:
            print(f'✓ 零速链路有效：归零后只滑行 {dist_c * 100:.1f} cm')
            print('  → 那么 motion.py 的「停不下来」是退出路径问题，不是底盘问题')

    except KeyboardInterrupt:
        print('\n中断，立即停车')
    finally:
        for _ in range(10):
            node.send(0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        node.motor_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
