#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wheel_map.py —— 逐个轮子短时通电，确认「通道 → 实际电机」的对应关系
------------------------------------------------------------------
每次只给一个轮子通电 PWM 25%，持续 1 秒，然后归零，停 1.5 秒再测下一个。
观察要点：
  · 这一次转的是哪个轮子？转向是向前还是向后？
  · 纵轴（带夹爪的轴）有没有跟着动？有就立刻断电并告诉我。

用法：
  python3 /home/pi/wheel_map.py             # 四个轮子按顺序各测一次
  python3 /home/pi/wheel_map.py --val 20    # 改通电强度
  python3 /home/pi/wheel_map.py --only front_left
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from robot_interfaces.srv import OutputCommand
from nav_msgs.msg import Odometry

WHEELS = ["front_left", "front_right", "rear_left", "rear_right"]
WHEEL_CN = {"front_left": "左前", "front_right": "右前",
            "rear_left": "左后", "rear_right": "右后"}


class Mapper(Node):
    def __init__(self):
        super().__init__("wheel_map")
        self.cli = {w: self.create_client(OutputCommand, f"/{w}_motor_pwm") for w in WHEELS}
        self.yaw = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def set_pwm(self, wheel, val):
        c = self.cli[wheel]
        if not c.service_is_ready():
            print(f"  {WHEEL_CN[wheel]} PWM 服务未就绪", flush=True)
            return
        req = OutputCommand.Request()
        req.val = float(val)
        fut = c.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
        res = fut.result()
        ok = bool(res.success) if res is not None else None
        print(f"  {WHEEL_CN[wheel]:3s} pwm={val:+5.1f} -> {ok}", flush=True)

    def spin(self, sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def all_zero(self):
        for w in WHEELS:
            self.set_pwm(w, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--val", type=float, default=25.0)
    ap.add_argument("--t", type=float, default=1.0)
    ap.add_argument("--only", default=None)
    args = ap.parse_args()

    rclpy.init()
    node = Mapper()
    try:
        wheels = [args.only] if args.only else WHEELS
        # 等服务发现完成，最多 8 秒
        for _ in range(80):
            if all(node.cli[w].service_is_ready() for w in wheels):
                break
            node.spin(0.1)
        for w in wheels:
            print(f"\n>>> 通电测试：{WHEEL_CN[w]}（{w}）  PWM {args.val}%  {args.t}s", flush=True)
            node.set_pwm(w, args.val)
            node.spin(args.t)
            node.set_pwm(w, 0)
            node.spin(1.5)
            if node.yaw is not None:
                print(f"    陀螺仪当前朝向 {math.degrees(node.yaw):+.0f} 度", flush=True)
        node.all_zero()
        print("\n全部归零，测试结束", flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.all_zero()
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
