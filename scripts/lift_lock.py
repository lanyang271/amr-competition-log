#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
纵轴（lifting）锁定 / 急停
==========================

作用：持续把升降轴的目标速度压成 0，避免它自己往下走。
用于「启动底层后先别让它动」的场景。

手段（同时上，哪条有效都会生效）：
  1) 以 20 Hz 往 /lifting_speed 发 Float32(0)
  2) 周期性调用 /lifting_motor_command val=0
  3) 周期性调用 /lifting_motor_pwm    val=0

用法：
  python3 /home/pi/lift_lock.py            # 一直锁，Ctrl-C 退出
  python3 /home/pi/lift_lock.py --sec 30   # 锁 30 秒后退出

⚠️ 这是软件压制，不是硬件急停。纵轴真失控时直接断电最快。
"""

import time
import argparse

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

try:
    from robot_interfaces.srv import OutputCommand
    MOTOR_SRV_OK = True
except ImportError:
    OutputCommand = None
    MOTOR_SRV_OK = False


class LiftLock(Node):
    def __init__(self):
        super().__init__('lift_lock')
        self.pub = self.create_publisher(Float32, '/lifting_speed', 10)
        self.cli_cmd = None
        self.cli_pwm = None
        if MOTOR_SRV_OK:
            self.cli_cmd = self.create_client(OutputCommand, '/lifting_motor_command')
            self.cli_pwm = self.create_client(OutputCommand, '/lifting_motor_pwm')

    def send_zero_topic(self):
        msg = Float32()
        msg.data = 0.0
        self.pub.publish(msg)

    def call_zero(self, cli, name):
        if cli is None:
            return None
        if not cli.service_is_ready():
            return False
        req = OutputCommand.Request()
        req.val = 0.0
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=0.8)
        res = fut.result()
        return ('ok' if res is not None and res.success else
                ('fail' if res is not None else 'timeout'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sec', type=float, default=0.0, help='0=一直锁')
    args = ap.parse_args()

    rclpy.init()
    node = LiftLock()
    print('纵轴锁定开始：/lifting_speed←0（20Hz），并周期性调用 motor_command/motor_pwm=0',
          flush=True)
    print('服务是否就绪：', end='', flush=True)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)
        ok = node.cli_cmd is not None and node.cli_cmd.service_is_ready()
        if ok:
            print('motor_command 可用', end='', flush=True)
            break
    ok2 = node.cli_pwm is not None and node.cli_pwm.service_is_ready()
    print('；motor_pwm ' + ('可用' if ok2 else '不可用'), flush=True)

    start = time.monotonic()
    last_call = 0.0
    try:
        while rclpy.ok() and (args.sec == 0.0 or time.monotonic() - start < args.sec):
            node.send_zero_topic()
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_call > 0.5:
                c1 = node.call_zero(node.cli_cmd, 'motor_command')
                c2 = node.call_zero(node.cli_pwm, 'motor_pwm')
                print(f'  t={now - start:5.1f}s  motor_command={c1}  motor_pwm={c2}',
                      flush=True)
                last_call = now
    except KeyboardInterrupt:
        print('\n中断', flush=True)
    finally:
        for _ in range(20):
            node.send_zero_topic()
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
