#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
/cmd_vel_safe 定量验证器

后台常驻订阅 /cmd_vel_safe，记录时间戳序列；配合发指令，量化验证：
  1. 空闲时持续为零
  2. 收到速度指令后原样透传
  3. 停发后 timeout 内自动归零
打印每条状态切换，最后给出统计。
"""

import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Probe(Node):
    def __init__(self):
        super().__init__('cmd_vel_probe')
        self.create_subscription(Twist, '/cmd_vel_safe', self.cb, 50)
        self.samples = []          # (t, lx, az)
        self.t0 = time.monotonic()

    def cb(self, msg):
        self.samples.append((time.monotonic() - self.t0, msg.linear.x, msg.angular.z))


def summarise(samples, t_from, t_to, label):
    seg = [s for s in samples if t_from <= s[0] < t_to]
    if not seg:
        print(f'  {label}: 无数据')
        return
    lx = [s[1] for s in seg]
    az = [s[2] for s in seg]
    uniq_lx = sorted({round(v, 4) for v in lx})
    print(f'  {label}: {len(seg)} 帧 | linear.x 取值 {uniq_lx[:6]} | '
          f'最大 {max(lx):.4f} | angular.z 最大 {max(az):.4f}')


def main():
    rclpy.init()
    node = Probe()
    print(f'[probe] 开始订阅 /cmd_vel_safe，共观测 12 秒')
    print('        阶段划分: 0-2s 空闲 | 2-6s 持续 0.15 | 6-9s 停发 | 9-12s 再给 0.15\n')

    import threading
    pub_node = rclpy.create_node('probe_publisher')

    def publish(x, duration):
        pub = pub_node.create_publisher(Twist, '/cmd_vel', 10)
        end = time.monotonic() + duration
        while time.monotonic() < end:
            m = Twist()
            m.linear.x = x
            pub.publish(m)
            time.sleep(0.05)

    def drive():
        time.sleep(2.0)
        publish(0.15, 4.0)      # 2-6s 持续发
        time.sleep(3.0)          # 6-9s 停发
        publish(0.15, 3.0)      # 9-12s 再发

    th = threading.Thread(target=drive, daemon=True)
    th.start()

    end = time.monotonic() + 12.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)

    s = node.samples
    print(f'[probe] 共收到 {len(s)} 帧\n')
    summarise(s, 0.5, 2.0, '空闲段(0.5-2s) 期望=0')
    summarise(s, 2.3, 5.8, '跟随段(2.3-5.8s) 期望=0.15')
    summarise(s, 6.6, 8.8, '停发段(6.6-8.8s) 期望=0')
    summarise(s, 9.3, 11.8, '再跟随(9.3-11.8s) 期望=0.15')

    # 找出从 0.15 掉到 0 的时刻，量超时延迟
    drop = None
    for i in range(1, len(s)):
        if abs(s[i - 1][1] - 0.15) < 1e-3 and abs(s[i][1]) < 1e-6:
            if 5.5 < s[i][0] < 8.5:
                drop = s[i][0]
                break
    if drop:
        print(f'\n[probe] 停发后归零时刻 = {drop:.2f}s（停发点约 6.0s，延迟 {drop - 6.0:.2f}s）')

    node.destroy_node()
    pub_node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
