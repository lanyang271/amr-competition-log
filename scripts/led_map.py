#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LED 通道映射测试
------------------------------------------------------------
逐个点亮每一路输出，找出「哪个服务 -> 哪个灯」。
用于这台只有 RUNNING / STOPPED 两个面板灯的机器人。

用法：
    python3 led_map.py            # 默认每一步 7 秒
    python3 led_map.py --hold 10
    python3 led_map.py --only red_light   # 只测某一路
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from robot_interfaces.srv import OutputCommand
from rclpy.executors import ExternalShutdownException

LIGHTS = ["continuous_light", "red_light", "green_light", "yellow_light"]
PANEL = ["start_led", "reset_led", "stop_led"]
BUZZER = "buzzer"
OUTS = LIGHTS + PANEL + [BUZZER]

# 每一步：(标题, 要点亮的 {服务: 值})
STEPS = [
    ("第 0 步  全部关闭            -> 两个灯应该都灭", {}),
    ("第 1 步  start_led = 1       -> 看 RUNNING 绿灯", {"start_led": 1}),
    ("第 2 步  stop_led = 1        -> 看 STOPPED 红灯", {"stop_led": 1}),
    ("第 3 步  reset_led = 1       -> 看 RESET 按钮附近", {"reset_led": 1}),
    ("第 4 步  continuous_light=1  -> 看有没有灯亮", {"continuous_light": 1}),
    ("第 5 步  red_light = 1       -> 看有没有灯亮", {"red_light": 1}),
    ("第 6 步  green_light = 1     -> 看有没有灯亮", {"green_light": 1}),
    ("第 7 步  yellow_light = 1    -> 看有没有灯亮", {"yellow_light": 1}),
    ("第 8 步  buzzer = 1          -> 听有没有响", {"buzzer": 1}),
    ("第 9 步  全部关闭            -> 两个灯应该都灭", {}),
]


class Mapper(Node):
    def __init__(self):
        super().__init__("led_map")
        self.srv = {}
        self.ok = {}
        for name in OUTS:
            self.srv[name] = self.create_client(OutputCommand, f"/{name}_command")
        for name, cli in self.srv.items():
            self.ok[name] = cli.wait_for_service(timeout_sec=2.0)

    def set(self, name, val):
        cli = self.srv[name]
        if not self.ok.get(name):
            self.ok[name] = cli.wait_for_service(timeout_sec=2.0)
        if not self.ok.get(name):
            return None
        req = OutputCommand.Request()
        req.val = float(val)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        res = fut.result()
        return res.success if res is not None else None

    def all_off(self):
        for n in OUTS:
            self.set(n, 0)


def apply(node, mapping):
    node.all_off()
    if not mapping:
        return {}
    got = {}
    for name, val in mapping.items():
        got[name] = node.set(name, val)
    return got


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hold", type=float, default=7.0, help="每一步保持秒数")
    ap.add_argument("--only", default="", help="只测某一路，例如 red_light")
    args = ap.parse_args()

    rclpy.init()
    node = Mapper()

    miss = [n for n, v in node.ok.items() if not v]
    if miss:
        print(f"!! 以下服务没就绪: {miss}")

    steps = STEPS
    if args.only:
        steps = [("单路测试  %s = 1" % args.only, {args.only: 1})]

    total = len(steps) * (args.hold + 1.0)
    print("\n" + "#" * 56)
    print(f"  共 {len(steps)} 步，每步 {args.hold:.0f} 秒，总计约 {total:.0f} 秒")
    print("  请盯住面板上的 RUNNING(绿) 和 STOPPED(红)")
    print("#" * 56 + "\n", flush=True)
    time.sleep(2)

    for label, mapping in steps:
        got = apply(node, mapping)
        print("=" * 56)
        print(f"  {label}")
        if got:
            detail = "  ".join(f"{k}={v}" for k, v in got.items())
            print(f"  返回: {detail}")
        print("=" * 56, flush=True)
        time.sleep(args.hold)

    apply(node, {})
    print("\n全部关闭，测试结束。", flush=True)

    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
