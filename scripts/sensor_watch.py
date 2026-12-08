#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sensor_data 观测器 —— 不靠眼睛判断轮子到底转没转

背景：
    /odom 在这台车上是假数据（twist.linear.x 恒 0、position 恒 0），
    但 /sensor_data 里有真实编码器和转速：
        fr_rpm / rr_rpm / fl_rpm / rl_rpm   （实际转速，double）
        fr_enc / rr_enc / fl_enc / rl_enc   （编码器累计计数，int32）
        start_button / reset_button / stop_button
        lift_enc / lift_rpm

用途：
    1. 判断"发了零速之后轮子到底停没停"（看 rpm 是否归零、enc 是否停止增长）
    2. 给"按米走"提供真实位移（enc 增量），替代假的 /odom
    3. 读启动按钮，配合评分要求的启动方式

运行：
    python3 /home/pi/sensor_watch.py                # 持续打印，Ctrl-C 结束
    python3 /home/pi/sensor_watch.py -d 10          # 只观察 10 秒
    python3 /home/pi/sensor_watch.py --summary      # 只打印统计结论
"""

import argparse
import time
import sys

import rclpy
from rclpy.node import Node
from robot_interfaces.msg import SensorData

WHEELS = ['fl', 'fr', 'rl', 'rr']


class SensorWatch(Node):
    def __init__(self):
        super().__init__('sensor_watch_node')
        self.latest = None
        self.count = 0
        self.t0 = time.time()
        self.create_subscription(SensorData, '/sensor_data', self.cb, 10)
        # 记录每个轮子的 enc 轨迹，用于判断是否还在动
        self.enc_hist = {w: [] for w in WHEELS}

    def cb(self, msg):
        self.latest = msg
        self.count += 1
        for w in WHEELS:
            self.enc_hist[w].append(getattr(msg, f'{w}_enc'))

    def fmt(self, m):
        rpm = ' '.join(f'{w}={getattr(m, w + "_rpm"):7.2f}' for w in WHEELS)
        enc = ' '.join(f'{w}={getattr(m, w + "_enc"):7d}' for w in WHEELS)
        btn = []
        if m.start_button:
            btn.append('START')
        if m.reset_button:
            btn.append('RESET')
        if m.stop_button:
            btn.append('STOP')
        return f'rpm[{rpm}] enc[{enc}] lift_enc={m.lift_enc:6d} btn={"|".join(btn) or "-"}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-d', '--duration', type=float, default=0, help='观察秒数，0=一直跑')
    ap.add_argument('--summary', action='store_true', help='只打印统计结论')
    ap.add_argument('--interval', type=float, default=0.5, help='打印间隔秒')
    args = ap.parse_args()

    rclpy.init()
    node = SensorWatch()

    print('=== 等待 /sensor_data ... ===')
    t_wait = time.time()
    while node.latest is None and time.time() - t_wait < 10:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.latest is None:
        print('[!] 10 秒内没收到 /sensor_data，检查底层是否启动')
        rclpy.shutdown()
        sys.exit(1)

    print(f'[OK] 收到数据，共 {node.count} 帧')
    print(node.fmt(node.latest))

    t0 = time.time()
    last_print = 0.0
    while True:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time() - t0
        if args.duration and now > args.duration:
            break
        if not args.summary and now - last_print >= args.interval:
            last_print = now
            if node.latest:
                print(f'[{now:6.2f}s] {node.fmt(node.latest)}')

    # 统计
    print('\n=== 统计（整个观察窗口）===')
    for w in WHEELS:
        h = node.enc_hist[w]
        if not h:
            print(f'  {w}: 无数据')
            continue
        delta = h[-1] - h[0]
        print(f'  {w}: enc {h[0]} -> {h[-1]}  (增量 {delta:+d})  '
              f'{"在动" if abs(delta) > 3 else "静止"}')
    m = node.latest
    print(f'  帧数: {node.count}  约 {node.count / max(0.01, now):.1f} Hz')
    print(f'  lift_enc={m.lift_enc}  lifting_limit={m.lifting_limit}')

    rclpy.shutdown()


if __name__ == '__main__':
    main()
