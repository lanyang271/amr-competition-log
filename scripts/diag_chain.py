#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
控制链路诊断：/cmd_vel  ->  watchdog  ->  /cmd_vel_safe  ->  controller_node  ->  /odom

用途：车"发了指令不动"或"动了停不下来"时，定位断在哪一环。

运行：
  sudo -E env "PATH=$PATH" ... python3 /home/pi/diag_chain.py

输出每 0.5 秒一行：
  TX=我发出的速度 | SAFE=看门狗转发的速度 | ODOM=里程计位置
"""

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Diag(Node):
    def __init__(self):
        super().__init__('chain_diag')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.safe = None
        self.odom = None
        self.safe_count = 0
        self.odom_count = 0
        self.create_subscription(Twist, '/cmd_vel_safe', self.on_safe, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.tx = (0.0, 0.0)

    def on_safe(self, m):
        self.safe = (m.linear.x, m.angular.z)
        self.safe_count += 1

    def on_odom(self, m):
        p = m.pose.pose.position
        self.odom = (p.x, p.y)
        self.odom_count += 1

    def tick(self, vx, vz):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(vz)
        self.pub.publish(t)
        self.tx = (vx, vz)


def fmt(t):
    return 'None' if t is None else f'({t[0]:+.2f}, {t[1]:+.2f})'


def main():
    rclpy.init()
    node = Diag()
    print('=== 阶段1：静默监听 2 秒（不发指令，看看门狗是否在发零速）===')
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        if int((time.monotonic() - t0) * 2) != int((time.monotonic() - t0 - 0.05) * 2):
            print(f'  TX={fmt(node.tx)} SAFE={fmt(node.safe)} ODOM={fmt(node.odom)} '
                  f'[safe_msg={node.safe_count} odom_msg={node.odom_count}]')

    print('=== 阶段2：发布前进 0.15 m/s 共 2 秒 ===')
    t0 = time.monotonic()
    period = 0.05
    last_print = -1
    while time.monotonic() - t0 < 2.0:
        node.tick(0.15, 0.0)
        rclpy.spin_once(node, timeout_sec=period)
        sec = int((time.monotonic() - t0) * 2)
        if sec != last_print:
            last_print = sec
            print(f'  t={time.monotonic()-t0:4.1f}s TX={fmt(node.tx)} '
                  f'SAFE={fmt(node.safe)} ODOM={fmt(node.odom)}')

    print('=== 阶段3：停止，监听 1.5 秒（验证看门狗归零 + 车是否真停）===')
    t0 = time.monotonic()
    last_print = -1
    while time.monotonic() - t0 < 1.5:
        node.tick(0.0, 0.0)
        rclpy.spin_once(node, timeout_sec=period)
        sec = int((time.monotonic() - t0) * 2)
        if sec != last_print:
            last_print = sec
            print(f'  t={time.monotonic()-t0:4.1f}s TX={fmt(node.tx)} '
                  f'SAFE={fmt(node.safe)} ODOM={fmt(node.odom)}')

    print('=== 汇总 ===')
    print(f'  /cmd_vel_safe 收到 {node.safe_count} 条 -> 看门狗链路'
          + ('正常' if node.safe_count > 0 else '**断**（看门狗没转发）'))
    print(f'  /odom 收到 {node.odom_count} 条 -> 底层里程计'
          + ('正常' if node.odom_count > 0 else '**断**（底层没发布）'))
    print(f'  最终 odom 位置 {fmt(node.odom)}（与起始比较可判断是否真走了）')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
