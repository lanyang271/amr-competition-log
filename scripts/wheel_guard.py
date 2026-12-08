#!/usr/bin/env python3
"""wheel_guard.py —— 轮子超时兜底保护（常驻）

解决什么问题：
    twist_subscriber 在 /cmd_vel 归零时不会把零速下发给电机，导致"显示已停车、
    车却继续动"。如果控制脚本被 kill -9、SSH 断开、或程序异常退出，
    脚本内的停车逻辑不会执行，车就会一直跑。

本节点做什么：
    订阅 /cmd_vel_safe，只要它持续为零超过 TIMEOUT 秒，就直接调用四个轮子的
    motor_command 服务把目标速度置 0。这样不管上层发生什么，轮子都会被兜住。

与 motion.py 的关系：
    motion.py 自己会停车；本节点是"最后一道软件保险"，两者不冲突
    （运动期间 /cmd_vel_safe 非零，本节点不动作）。

用法：
    python3 wheel_guard.py
  建议和 run_robot.sh 一起常驻启动。
"""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

try:
    from robot_interfaces.srv import OutputCommand
    SRV_OK = True
except ImportError:
    OutputCommand = None
    SRV_OK = False

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']

TIMEOUT = 0.5      # /cmd_vel_safe 持续为零超过该秒数 -> 硬停
COOLDOWN = 1.0     # 两次硬停之间最小间隔，避免刷爆服务
EPS = 1e-6


class WheelGuard(Node):
    def __init__(self):
        super().__init__('wheel_guard')
        now = time.monotonic()
        self.last_nonzero = now
        self.last_kick = 0.0

        self.srv_clients = {}
        if SRV_OK:
            for w in WHEELS:
                self.srv_clients[w] = self.create_client(
                    OutputCommand, f'/{w}_motor_command')
        else:
            self.get_logger().error('robot_interfaces 未导入，无法硬停')

        self.create_subscription(Twist, '/cmd_vel_safe', self.on_cmd, 10)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(
            f'wheel_guard 启动：零速持续 {TIMEOUT}s -> 四轮电机置零')

    def on_cmd(self, msg):
        if abs(msg.linear.x) > EPS or abs(msg.angular.z) > EPS:
            self.last_nonzero = time.monotonic()

    def tick(self):
        now = time.monotonic()
        if now - self.last_nonzero <= TIMEOUT:
            return
        if now - self.last_kick < COOLDOWN:
            return
        self.last_kick = now
        self.kick_wheels()

    def kick_wheels(self):
        for w, cli in self.srv_clients.items():
            if not cli.service_is_ready():
                continue
            req = OutputCommand.Request()
            req.val = 0.0
            cli.call_async(req)
        self.get_logger().debug('已向四轮下发置零')


def main():
    rclpy.init()
    node = WheelGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.kick_wheels()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
