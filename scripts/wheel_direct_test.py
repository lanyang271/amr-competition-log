#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
四轮直控测试（wheel_direct_test.py）
====================================

绕过 /cmd_vel 和 twist_subscriber，直接给四个轮子写目标转速。
这样做的原因：/cmd_vel 那条链在这台车上不可用——
  a) 收到零速不执行，轮子保持最后速度一直转
  b) 还会把速度写进升降轴（lifting），导致纵轴往下压

它有 4 个阶段，轮子架空时看得很清楚：
  阶段 1  front_left = VAL      只让一个轮转
  阶段 2  front_left = 0        看这个轮能不能停（关键！）
  阶段 3  四个轮子 = VAL        看单位是否合理
  阶段 4  四个轮子 = 0          看能否整体停车

VAL 的单位大概率是 rpm（配置里 accel_limit 单位是 rpm/s，
PID 输出限幅 ±100 是 PWM 百分比）。10 属于很慢，50 比较明显。

用法：
  python3 /home/pi/wheel_direct_test.py              # 默认 val=10
  python3 /home/pi/wheel_direct_test.py --val 30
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
WHEEL_CN = {'front_left': '左前', 'front_right': '右前',
            'rear_left': '左后', 'rear_right': '右后'}


def banner(msg):
    print('\n' + '=' * 64, flush=True)
    print(f'>>> {msg}', flush=True)
    print('=' * 64, flush=True)


class WheelTest(Node):
    def __init__(self):
        super().__init__('wheel_direct_test')
        self.cli = {}
        for w in WHEELS:
            self.cli[w] = self.create_client(OutputCommand, f'/{w}_motor_command')

    def set_val(self, wheels, val):
        for w in wheels:
            c = self.cli[w]
            if not c.service_is_ready():
                print(f'  {WHEEL_CN[w]}({w}) 服务未就绪，跳过', flush=True)
                continue
            req = OutputCommand.Request()
            req.val = float(val)
            fut = c.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=1.5)
            res = fut.result()
            ok = bool(res.success) if res is not None else None
            print(f'  {WHEEL_CN[w]:4s} {w:12s} val={val:6.1f} → '
                  f'{"success=True" if ok else ("success=False" if ok is False else "无响应")}',
                  flush=True)

    def hold(self, sec, tag):
        """保持一段时间（不发任何东西），定期打印心跳"""
        start = time.monotonic()
        nxt = start
        while time.monotonic() - start < sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now >= nxt:
                print(f'  [{tag}] {now - start:.1f}s …', flush=True)
                nxt = now + 1.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--val', type=float, default=10.0, help='目标转速（大概率 rpm）')
    args = ap.parse_args()

    if not MOTOR_SRV_OK:
        print('robot_interfaces 导入失败，先 source 环境')
        return

    rclpy.init()
    node = WheelTest()
    ready = WHEELS
    print('等待四个电机服务...', flush=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 10:
        rclpy.spin_once(node, timeout_sec=0.2)
        if all(c.service_is_ready() for c in node.cli.values()):
            break
    ready = [w for w, c in node.cli.items() if c.service_is_ready()]
    print(f'就绪的轮子：{ready}', flush=True)
    if not ready:
        print('一个都没有就绪，确认底层是否在跑')
        return

    try:
        banner(f'阶段 1：只给左前轮 val={args.val} —— 看它转不转')
        node.set_val(['front_left'], args.val)
        node.hold(3.0, '阶段1')

        banner('阶段 2：左前轮 val=0 —— 看它停不停（这一步最关键）')
        node.set_val(['front_left'], 0.0)
        node.hold(3.0, '阶段2')

        banner(f'阶段 3：四个轮子 val={args.val} —— 看方向是否一致')
        node.set_val(ready, args.val)
        node.hold(3.0, '阶段3')

        banner('阶段 4：四个轮子 val=0 —— 看整体能否停车')
        node.set_val(ready, 0.0)
        node.hold(3.0, '阶段4')

        banner('测试结束。请回答：阶段 2 和阶段 4 的轮子停住了吗？'
               f'（val={args.val} 转得快不快？）')

    except KeyboardInterrupt:
        print('\n中断', flush=True)
    finally:
        # 无论如何把四个轮子置 0
        for _ in range(3):
            node.set_val(ready, 0.0)
            node.hold(0.2, '收尾')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
