#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PWM 通道测试（pwm_test.py）
===========================

直接给四个轮子写 PWM 百分比（±100），绕过速度闭环。
用来判断：轮子到底能不能被驱动、pwm=0 能不能停。

节奏：
  四轮 pwm=VAL  4 秒  →  四轮 pwm=0  6 秒（关键观察）

用法：
  python3 /home/pi/pwm_test.py             # 默认 20%
  python3 /home/pi/pwm_test.py --val 35
  python3 /home/pi/pwm_test.py --val 20 --wheels front_left   # 只测一个轮
"""

import time
import argparse

import rclpy
from rclpy.node import Node

try:
    from robot_interfaces.srv import OutputCommand
    MOTOR_SRV_OK = True
except ImportError:
    OutputCommand = None
    MOTOR_SRV_OK = False

ALL_WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


class PwmTest(Node):
    def __init__(self, wheels):
        super().__init__('pwm_test')
        self.wheels = wheels
        self.cli = {w: self.create_client(OutputCommand, f'/{w}_motor_pwm') for w in wheels}

    def set_all(self, val):
        for w, c in self.cli.items():
            if not c.service_is_ready():
                print(f'  {w} 服务未就绪', flush=True)
                continue
            req = OutputCommand.Request()
            req.val = float(val)
            fut = c.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=1.5)
            res = fut.result()
            ok = bool(res.success) if res is not None else None
            print(f'  {w:12s} pwm={val:+6.1f} → '
                  f'{"success=True" if ok else ("success=False" if ok is False else "无响应")}',
                  flush=True)

    def wait(self, sec, label):
        start = time.monotonic()
        nxt = start
        while time.monotonic() - start < sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now >= nxt:
                print(f'  [{label}] 还剩 {sec - (now - start):.0f}s', flush=True)
                nxt = now + 2.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--val', type=float, default=20.0)
    ap.add_argument('--wheels', default='all')
    args = ap.parse_args()

    if not MOTOR_SRV_OK:
        print('robot_interfaces 导入失败')
        return

    wheels = ALL_WHEELS if args.wheels == 'all' else [args.wheels]

    rclpy.init()
    node = PwmTest(wheels)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 10:
        rclpy.spin_once(node, timeout_sec=0.2)
        if any(c.service_is_ready() for c in node.cli.values()):
            break

    try:
        print(f'\n########## 给 {wheels} PWM={args.val}（4 秒）##########', flush=True)
        node.set_all(args.val)
        node.wait(4.0, '转')

        print('\n########## 现在 PWM=0，应该停（6 秒）——看轮子 ##########', flush=True)
        node.set_all(0.0)
        node.wait(6.0, '停')

        print('\n>>> 结束：转的时候动了吗？0 的时候停了吗？', flush=True)

    except KeyboardInterrupt:
        print('\n中断', flush=True)
    finally:
        for _ in range(3):
            node.set_all(0.0)
            node.wait(0.2, '收尾')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
