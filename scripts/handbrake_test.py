#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
逐级停车测试（handbrake_test.py）
=================================

轮子架空时用。目的：找出唯一真正能让四个轮子停下来的那一级。

流程（每级 5 秒，屏幕有醒目分隔，你只需观察轮子在哪一级停）：

  准备    发 0.12 m/s 1.5 秒 —— 四个轮子转起来
  LEVEL 1 只把 /cmd_vel 归零（看门狗通道）       观察 5 s
  LEVEL 2 再叠四轮 motor_command = 0              观察 5 s
  LEVEL 3 再叠四轮 motor_pwm = 0                  观察 5 s
  LEVEL 4 都无效时：提示人工处理

用法：
  python3 /home/pi/handbrake_test.py
  python3 /home/pi/handbrake_test.py --speed 0.15
"""

import time
import argparse

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

try:
    from robot_interfaces.srv import OutputCommand
    MOTOR_SRV_OK = True
except ImportError:
    OutputCommand = None
    MOTOR_SRV_OK = False

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']
RATE = 20.0


def banner(msg):
    print('\n' + '=' * 64, flush=True)
    print(f'>>> {msg}', flush=True)
    print('=' * 64, flush=True)


class Tester(Node):
    def __init__(self):
        super().__init__('handbrake_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.safe_vx = None
        self.create_subscription(Twist, '/cmd_vel_safe', self._safe_cb, 10)
        self.motor_clients = {}
        if MOTOR_SRV_OK:
            for w in WHEELS:
                self.motor_clients[w] = self.create_client(
                    OutputCommand, f'/{w}_motor_command')
                self.create_client(OutputCommand, f'/{w}_motor_pwm')  # 预热

    def _safe_cb(self, msg):
        self.safe_vx = msg.linear.x

    def send(self, vx):
        t = Twist()
        t.linear.x = float(vx)
        self.cmd_pub.publish(t)

    def run(self, vx, dur, tag=''):
        """持续发 vx 共 dur 秒，每 0.5 秒打一行状态"""
        period = 1.0 / RATE
        start = time.monotonic()
        nxt = start
        while time.monotonic() - start < dur:
            self.send(vx)
            rclpy.spin_once(self, timeout_sec=period)
            now = time.monotonic()
            if now >= nxt:
                safe = self.safe_vx if self.safe_vx is not None else float('nan')
                print(f'  {tag} t={now - start:4.1f}s  cmd={vx:+.2f}  '
                      f'safe={safe:+.2f}', flush=True)
                nxt = now + 0.5

    def _call(self, srv_name, val):
        cli = self.create_client(OutputCommand, srv_name)
        if not cli.wait_for_service(timeout_sec=2.0):
            return f'{srv_name} 不可用'
        req = OutputCommand.Request()
        req.val = float(val)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=1.5)
        res = fut.result()
        return 'success=True' if (res is not None and res.success) else \
               ('success=False' if res is not None else '无响应')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.12)
    args = ap.parse_args()

    rclpy.init()
    node = Tester()
    print('等待话题...', flush=True)
    node.run(0.0, 1.0, '预热')

    try:
        banner(f'准备：发 {args.speed:.2f} m/s 共 1.5 秒，让四个轮子转起来')
        node.run(args.speed, 1.5, '加速')

        banner('LEVEL 1：只把 /cmd_vel 归零（看门狗 0.4s 后应发 0）—— 看轮子停没停')
        node.run(0.0, 5.0, 'L1')

        banner('LEVEL 2：叠加四轮 motor_command = 0 —— 看轮子停没停')
        for w in WHEELS:
            print(f'  {w:12s} motor_command=0 -> {node._call(f"/{w}_motor_command", 0.0)}',
                  flush=True)
        node.run(0.0, 5.0, 'L2')

        banner('LEVEL 3：叠加四轮 motor_pwm = 0 —— 看轮子停没停')
        for w in WHEELS:
            print(f'  {w:12s} motor_pwm=0 -> {node._call(f"/{w}_motor_pwm", 0.0)}',
                  flush=True)
        node.run(0.0, 5.0, 'L3')

        banner('测试结束。请回答：轮子是在 LEVEL 1 / 2 / 3 中的哪一级停下来的？')

    except KeyboardInterrupt:
        print('\n中断', flush=True)
    finally:
        for _ in range(20):
            node.send(0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        for w in WHEELS:
            node._call(f'/{w}_motor_command', 0.0)
            node._call(f'/{w}_motor_pwm', 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
