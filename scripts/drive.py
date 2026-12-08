#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
drive.py —— 走 /chassis_ctrl 高层通道的运动脚本
============================================================
背景（这台车的实际情况）：
  · /cmd_vel -> twist_subscriber 会锁存速度，发 0 不生效，不能用
  · /chassis_ctrl 直接驱动电机，取消（cancel_goal）能可靠停住  ← 用这条
  · 位置反馈是死的（编码器恒 0、/odom 恒 0），所以底盘永远"到不了"，
    动作不会自己结束，必须客户端计时后取消

因此所有动作 = 发目标 + 计时 + 取消。距离/角度靠标定换算成时间。

用法
------------------------------------------------------------
  python3 drive.py fwd 100              # 前进 100cm（按标定换算时间）
  python3 drive.py back 50              # 后退 50cm
  python3 drive.py turn -90             # 原地转 -90 度（负数=右转）
  python3 drive.py fwd 100 --speed 30   # 指定速度百分比
  python3 drive.py raw 3.0 --mode Rotate --theta 90   # 直接按时长跑
  python3 drive.py seq "fwd 100, turn -90, fwd 50"
  python3 drive.py calib-fwd --t 3      # 标定：走 3 秒，量出距离
  python3 drive.py calib-turn --t 3     # 标定：转 3 秒，量出角度
  python3 drive.py calib-set --cm 45    # 把刚量到的距离写进标定
  python3 drive.py calib-show

标定文件：/home/pi/drive_calib.json
"""
import argparse
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from robot_interfaces.action import ChassisCtrl
from rclpy.executors import ExternalShutdownException

CALIB_PATH = "/home/pi/drive_calib.json"

# 标定默认值（没标定过时用，误差会比较大）
DEF = {
    "speed": 20.0,        # 默认速度百分比
    "cm_per_s": 20.0,     # 速度 20 时每秒走多少厘米
    "deg_per_s": 45.0,    # 转 3 秒的量，换算成每秒多少度
    "turn_speed": 0.0,    # Rotate 模式速度（厂商传 0）
    "margin": 0.15,       # 时间余量
}

SAFE_MAX_T = 12.0         # 单段最长执行时间，防止跑飞


def load_calib():
    c = dict(DEF)
    try:
        with open(CALIB_PATH, "r", encoding="utf-8") as f:
            c.update(json.load(f))
    except Exception:
        pass
    return c


def save_calib(c):
    with open(CALIB_PATH, "w", encoding="utf-8") as f:
        json.dump(c, f, ensure_ascii=False, indent=2)
    print(f"标定已保存 -> {CALIB_PATH}")
    print(json.dumps(c, ensure_ascii=False, indent=2))


class Driver(Node):
    def __init__(self):
        super().__init__("drive")
        self.cli = ActionClient(self, ChassisCtrl, "chassis_ctrl")
        self.gh = None

    def ready(self, timeout=6.0):
        return self.cli.wait_for_server(timeout_sec=timeout)

    def _mk_goal(self, mode, x, y, theta, speed):
        g = ChassisCtrl.Goal()
        g.move_mode = str(mode)
        g.target_x = float(x)
        g.target_y = float(y)
        g.target_theta = float(theta)
        g.speed = float(speed)
        return g

    def run(self, mode, x, y, theta, speed, dur, label=""):
        """发目标，跑 dur 秒，然后取消"""
        if dur <= 0:
            return
        dur = min(float(dur), SAFE_MAX_T)
        goal = self._mk_goal(mode, x, y, theta, speed)

        print(f"  -> {label or mode}  dur={dur:.2f}s  "
              f"(mode={mode} x={x} y={y} theta={theta} speed={speed})",
              flush=True)

        fut = self.cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print("  !! 目标被拒绝", flush=True)
            return False
        self.gh = gh

        t0 = time.time()
        try:
            while time.time() - t0 < dur:
                rclpy.spin_once(self, timeout_sec=0.05)
        finally:
            self._cancel(gh)
        # 给服务器一点时间落地
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)
        print("  -- 已取消，应已停住", flush=True)
        return True

    def _cancel(self, gh):
        try:
            fut = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        except Exception as e:
            print(f"  !! 取消失败: {e}", flush=True)

    def rotate(self, deg, deg_per_s, turn_speed, margin):
        dur = abs(deg) / max(deg_per_s, 1e-6) * (1 + margin)
        return self.run("Rotate", 0.0, 0.0, deg, turn_speed, dur,
                        label=f"转 {deg:+.0f} 度")

    def move(self, cm, speed, cm_per_s, margin):
        dur = abs(cm) / max(cm_per_s, 1e-6) * (1 + margin)
        x = cm if cm >= 0 else cm
        return self.run("Straight2Point", x, 0.0, 0.0, speed, dur,
                        label=f"{'前' if cm >= 0 else '后'}进 {abs(cm):.0f}cm")


def parse_steps(text):
    """把 "fwd 100, turn -90" 解析成 [(kind, value), ...]"""
    out = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        bits = part.split()
        if len(bits) < 2:
            raise ValueError(f"看不懂这一段: {part}")
        kind = bits[0].lower()
        val = float(bits[1])
        out.append((kind, val))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", nargs="?", default="help",
                    help="fwd/back/turn/seq/raw/calib-fwd/calib-turn/calib-set/calib-show")
    ap.add_argument("value", nargs="?", type=float, default=None)
    ap.add_argument("--speed", type=float, default=None)
    ap.add_argument("--t", type=float, default=3.0)
    ap.add_argument("--mode", default="Straight2Point")
    ap.add_argument("--theta", type=float, default=0.0)
    ap.add_argument("--x", type=float, default=0.0)
    ap.add_argument("--y", type=float, default=0.0)
    ap.add_argument("--cm", type=float, default=None)
    ap.add_argument("--deg", type=float, default=None)
    args = ap.parse_args()

    calib = load_calib()
    speed = args.speed if args.speed is not None else calib["speed"]
    margin = calib["margin"]

    if args.cmd in ("help", "-h", "--help"):
        print(__doc__)
        return

    if args.cmd == "calib-show":
        print(json.dumps(calib, ensure_ascii=False, indent=2))
        return

    rclpy.init()
    node = Driver()

    try:
        if not node.ready():
            print("!! chassis_ctrl 不可用：底层没启动？")
            return

        if args.cmd in ("fwd", "back"):
            if args.value is None:
                print("!! 需要距离，例如: fwd 100")
                return
            cm = args.value if args.cmd == "fwd" else -args.value
            node.move(cm, speed, calib["cm_per_s"], margin)

        elif args.cmd == "turn":
            if args.value is None:
                print("!! 需要角度，例如: turn -90")
                return
            node.rotate(args.value, calib["deg_per_s"],
                        calib["turn_speed"], margin)

        elif args.cmd == "raw":
            dur = args.value if args.value is not None else args.t
            node.run(args.mode, args.x, args.y, args.theta, speed, dur,
                     label="raw")

        elif args.cmd == "seq":
            if len(sys.argv) < 3:
                print('!! 例如: seq "fwd 100, turn -90, fwd 50"')
                return
            for kind, val in parse_steps(sys.argv[2]):
                if kind in ("fwd", "back"):
                    cm = val if kind == "fwd" else -val
                    node.move(cm, speed, calib["cm_per_s"], margin)
                elif kind == "turn":
                    node.rotate(val, calib["deg_per_s"],
                                calib["turn_speed"], margin)
                else:
                    print(f"  ?? 跳过未知动作: {kind}")
                time.sleep(0.4)

        elif args.cmd == "calib-fwd":
            print(f"标定：以 speed={speed} 走 {args.t}s，请量出实际距离")
            node.run("Straight2Point", 999.0, 0.0, 0.0, speed, args.t,
                     label=f"标定前进 {args.t}s")
            print(f"\n量完后执行: python3 drive.py calib-set --cm <量到的厘米数>")

        elif args.cmd == "calib-turn":
            print(f"标定：转 {args.t}s，请量出实际角度")
            node.run("Rotate", 0.0, 0.0, 999.0, calib["turn_speed"], args.t,
                     label=f"标定转向 {args.t}s")
            print(f"\n量完后执行: python3 drive.py calib-set --deg <量到的度数>")

        elif args.cmd == "calib-set":
            changed = []
            if args.cm is not None:
                calib["cm_per_s"] = round(args.cm / args.t, 2)
                changed.append(f"cm_per_s={calib['cm_per_s']}")
            if args.deg is not None:
                calib["deg_per_s"] = round(args.deg / args.t, 2)
                changed.append(f"deg_per_s={calib['deg_per_s']}")
            if not changed:
                print("!! 需要 --cm 或 --deg")
                return
            save_calib(calib)
            print("更新: " + ", ".join(changed))

        else:
            print(f"!! 未知命令: {args.cmd}")

    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, ExternalShutdownException):
        print("\n中断（已尝试取消当前动作）")
