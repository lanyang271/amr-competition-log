#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
高层底盘接口测试：Straight2Point + 主动取消
------------------------------------------------------------
目的：验证 /chassis_ctrl 这条官方高层通道
      ① 会不会动  ② 取消后电机停不停

不依赖编码器（编码器坏了），只观察 /cmd_vel_safe 是否归零。

用法：
    python3 chassis_test.py                 # 前进 30cm，3 秒后取消
    python3 chassis_test.py --x 50 --t 4
    python3 chassis_test.py --mode Straight2Pose --x 0 --y 0 --theta 0
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from robot_interfaces.action import ChassisCtrl
from rclpy.executors import ExternalShutdownException


class Tester(Node):
    def __init__(self):
        super().__init__("chassis_test")
        self.last_twist = None
        self.last_stamp = 0.0
        self.create_subscription(Twist, "/cmd_vel_safe", self._on_twist, 10)
        self.client = ActionClient(self, ChassisCtrl, "chassis_ctrl")

    def _on_twist(self, msg):
        self.last_twist = msg
        self.last_stamp = time.time()

    def twist_desc(self):
        if self.last_twist is None:
            return "(无数据)"
        t = self.last_twist
        age = time.time() - self.last_stamp
        return (f"vx={t.linear.x:+.3f} wz={t.angular.z:+.3f} "
                f"(最新帧 {age*1000:.0f}ms 前)")


def spin_for(node, sec, tag="", period=0.5):
    """在 sec 秒内持续自旋并打印 /cmd_vel_safe"""
    end = time.time() + sec
    i = 0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        i += 1
        if i % 4 == 0:
            print(f"    [{tag}] {node.twist_desc()}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="Straight2Point")
    ap.add_argument("--x", type=float, default=30.0, help="目标 x，单位 cm")
    ap.add_argument("--y", type=float, default=0.0)
    ap.add_argument("--theta", type=float, default=0.0, help="目标角度，单位度")
    ap.add_argument("--speed", type=float, default=20.0, help="速度百分比")
    ap.add_argument("--t", type=float, default=3.0, help="多少秒后取消")
    ap.add_argument("--after", type=float, default=5.0, help="取消后继续观察秒数")
    args = ap.parse_args()

    rclpy.init()
    node = Tester()

    print("#" * 56)
    print("  高层底盘接口测试")
    print(f"  模式 {args.mode}  目标 x={args.x} y={args.y} theta={args.theta}")
    print(f"  速度 {args.speed}   {args.t}s 后主动取消")
    print("#" * 56, flush=True)

    if not node.client.wait_for_server(timeout_sec=6.0):
        print("!! chassis_ctrl 动作服务器不可用（底层没启动？）")
        node.destroy_node()
        rclpy.shutdown()
        return

    print("\n[1] 取消前基准", flush=True)
    spin_for(node, 1.0, "基准")

    goal = ChassisCtrl.Goal()
    goal.move_mode = str(args.mode)
    goal.target_x = float(args.x)
    goal.target_y = float(args.y)
    goal.target_theta = float(args.theta)
    goal.speed = float(args.speed)

    print(f"\n[2] 发送目标 -> {args.mode} x={args.x}cm speed={args.speed}", flush=True)
    send_fut = node.client.send_goal_async(goal, feedback_callback=None)
    rclpy.spin_until_future_complete(node, send_fut, timeout_sec=5.0)
    gh = send_fut.result()
    if gh is None or not gh.accepted:
        print("!! 目标被拒绝（服务器未接受）")
        node.destroy_node()
        rclpy.shutdown()
        return
    print("    目标已被接受，开始执行", flush=True)

    print(f"\n[3] 执行中，观察 {args.t:.1f} 秒", flush=True)
    spin_for(node, args.t, "执行")

    print(f"\n[4] >>> 主动取消（cancel_goal）<<<", flush=True)
    cancel_fut = gh.cancel_goal_async()
    rclpy.spin_until_future_complete(node, cancel_fut, timeout_sec=5.0)
    print("    取消请求已发出", flush=True)

    print(f"\n[5] 取消后观察 {args.after:.1f} 秒，看是否归零", flush=True)
    spin_for(node, args.after, "取消后")

    final = node.twist_desc()
    print("\n" + "=" * 56)
    print(f"  最终 /cmd_vel_safe: {final}")
    print("=" * 56, flush=True)

    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, ExternalShutdownException):
        print("\n用户中断")
