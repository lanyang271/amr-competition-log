#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
四轮直控停车验证（stop_check.py）
=================================

只测一件事：直接给四个轮子写 0，轮子到底停不停。

节奏（故意把「停」拉长，方便用眼睛判断）：
  转 2 秒  →  停 6 秒（关键）  →  转 2 秒  →  停 6 秒（关键）

全程不发 /cmd_vel，只走 /<轮>_motor_command。

用法：
  python3 /home/pi/stop_check.py              # 默认 0.12 m/s
  python3 /home/pi/stop_check.py --val 0.08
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

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


class Check(Node):
    def __init__(self):
        super().__init__('stop_check')
        self.cli = {w: self.create_client(OutputCommand, f'/{w}_motor_command')
                    for w in WHEELS}

    def set_all(self, val):
        for w, c in self.cli.items():
            if not c.service_is_ready():
                continue
            req = OutputCommand.Request()
            req.val = float(val)
            c.call_async(req)          # 不等待，四个轮子同时发
        # 补 spin 让请求真的发出去
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.02)
        print(f'  已下发 val={val:+.2f} 给四个轮子', flush=True)

    def wait(self, sec, label):
        start = time.monotonic()
        nxt = start
        while time.monotonic() - start < sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now >= nxt:
                left = sec - (now - start)
                print(f'  [{label}] 还剩 {left:.0f}s', flush=True)
                nxt = now + 2.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--val', type=float, default=0.12)
    args = ap.parse_args()

    if not MOTOR_SRV_OK:
        print('robot_interfaces 导入失败')
        return

    rclpy.init()
    node = Check()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 10:
        rclpy.spin_once(node, timeout_sec=0.2)
        if all(c.service_is_ready() for c in node.cli.values()):
            break

    try:
        for rnd in (1, 2):
            print(f'\n########## 第 {rnd} 轮：开始转（2 秒） ##########', flush=True)
            node.set_all(args.val)
            node.wait(2.0, '转')

            print(f'\n########## 第 {rnd} 轮：现在应该停（6 秒）——看轮子停没停 ##########',
                  flush=True)
            node.set_all(0.0)
            node.wait(6.0, '停')

        print('\n>>> 测试结束：那两段 6 秒的「停」，轮子停住了吗？', flush=True)

    except KeyboardInterrupt:
        print('\n中断', flush=True)
    finally:
        for _ in range(5):
            node.set_all(0.0)
            node.wait(0.2, '收尾')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
