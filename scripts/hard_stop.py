#!/usr/bin/env python3
"""hard_stop.py —— 硬停车（绕过 /cmd_vel 链路）

为什么需要它：
    实测发现 /cmd_vel 发零速时，twist_subscriber 不会把零速下发给电机
    （它没有 publisher、没有 service client，零速疑似被内部死区丢弃）。
    所以单纯发 cmd_vel=0 车停不下来。

本工具做两件事：
    1) 照常发 /cmd_vel 零速（走看门狗，让安全层状态正常）
    2) 直接调四个轮子的 motor_command 服务，val=0.0（真正让电机停）

用法：
    python3 hard_stop.py          # 默认连发 5 轮
    python3 hard_stop.py 10       # 连发 10 轮
"""
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from robot_interfaces.srv import OutputCommand

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


class HardStop(Node):
    def __init__(self):
        super().__init__('hard_stop_tool')
        self.srv_clients = {}
        for w in WHEELS:
            self.srv_clients[w] = self.create_client(
                OutputCommand, f'/{w}_motor_command')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def zero_cmd_vel(self, frames=10):
        """先让 /cmd_vel 归零：看门狗随后会把 /cmd_vel_safe 也置零"""
        zero = Twist()
        for _ in range(frames):
            self.cmd_pub.publish(zero)
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop_wheels(self, rounds=5):
        """直接给四个电机下 0，这是真正生效的停车手段"""
        available = {}
        for w, cli in self.srv_clients.items():
            if cli.wait_for_service(timeout_sec=2.0):
                available[w] = cli
            else:
                print(f'[WARN] /{w}_motor_command 不可用，跳过')

        if not available:
            print('[ERROR] 四个电机命令服务都不可用，无法硬停')
            return False

        ok_all = True
        for i in range(rounds):
            for w, cli in available.items():
                req = OutputCommand.Request()
                req.val = 0.0
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
                if i == 0:
                    res = fut.result()
                    ok = bool(res.success) if res is not None else False
                    if not ok:
                        ok_all = False
                    print(f'  {w:12s} motor_command=0.0 -> success={ok}')
            rclpy.spin_once(self, timeout_sec=0.05)
        return ok_all


def main():
    rounds = 5
    if len(sys.argv) > 1:
        try:
            rounds = int(sys.argv[1])
        except ValueError:
            pass

    rclpy.init()
    node = HardStop()
    try:
        node.get_logger().warn('开始硬停车：cmd_vel 归零 + 四个电机直接置零')
        node.zero_cmd_vel()
        node.stop_wheels(rounds)
        node.zero_cmd_vel()
        node.get_logger().warn('硬停车指令已全部发出')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
