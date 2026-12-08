#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
calib_wizard.py —— 标定向导：走一段、你输入量到的数、自动算系数
=================================================================
不用记参数，一条命令走完一个标定：

  python3 /home/pi/calib_wizard.py fwd
      → 车前进 2 秒 → 提示输入实际厘米数 → 写入标定

  python3 /home/pi/calib_wizard.py turn
      → 车左转 2 秒 → 提示输入实际角度 → 写入标定

  python3 /home/pi/calib_wizard.py speed 15
      → 用速度 15 做前进标定

  python3 /home/pi/calib_wizard.py show
      → 看当前标定，并算出「走 100cm 需要多久」

时间、速度都可以改：
  python3 /home/pi/calib_wizard.py fwd --t 3 --speed 20
"""
import argparse
import json
import os
import subprocess
import sys

CALIB_PATH = "/home/pi/drive_calib.json"
PY = "/usr/bin/python3"
STEP = "/home/pi/step.py"
DEF = {"speed": 20.0, "cm_per_s": 20.0, "deg_per_s": 45.0,
       "turn_speed": 0.0, "margin": 0.15, "cm_per_rpm": 1.0, "calib_speed": 20.0}


def load():
    c = dict(DEF)
    try:
        with open(CALIB_PATH, encoding="utf-8") as f:
            c.update(json.load(f))
    except Exception:
        pass
    return c


def save(c):
    with open(CALIB_PATH, "w", encoding="utf-8") as f:
        json.dump(c, f, ensure_ascii=False, indent=2)


def run_step(*args):
    """调 step.py 执行动作（已带好环境由 step.sh 负责时用不到，这里直接调 python）"""
    cmd = [PY, STEP] + [str(a) for a in args]
    print("\n>>> " + " ".join(cmd), flush=True)
    subprocess.call(cmd)


def ask_float(tip, default=None):
    while True:
        s = input(tip).strip()
        if not s and default is not None:
            return default
        try:
            return float(s)
        except ValueError:
            print("  请输入数字")


def do_fwd(t, speed):
    c = load()
    print("=" * 56)
    print(f"  前进标定：速度 {speed}，走 {t} 秒")
    print("  请在车的侧面地上做个起点记号，走完量到终点")
    print("=" * 56)
    input("准备好后按 Enter 开始...")
    run_step("time", t, "--speed", speed)
    print("\n车已停下。现在量「起点到终点」的直线距离（厘米）。")
    cm = ask_float("实际走了多少厘米？")
    if cm <= 0.5:
        print("  距离太小，标定无效。检查车是否真的走了")
        return
    c["cm_per_s"] = round(cm / t, 2)
    c["calib_speed"] = float(speed)
    save(c)
    print(f"\n  已写入：速度 {speed} 时每秒走 {c['cm_per_s']:.1f} 厘米")
    print(f"  换算：走 100cm 需要 {100 / c['cm_per_s']:.1f} 秒")
    print(f"        走 200cm 需要 {200 / c['cm_per_s']:.1f} 秒")


def do_turn(t, speed):
    c = load()
    print("=" * 56)
    print(f"  转向标定：转 {t} 秒（正=左转）")
    print("  量法：地上放一条参考线，对齐车头，转完量车头新方向与原方向的夹角")
    print("=" * 56)
    input("准备好后按 Enter 开始...")
    run_step("rotate-time", t)
    print("\n车已停下。量一下车头转过了多少度。")
    deg = ask_float("转了多少度？（右转填负数）")
    if abs(deg) < 1:
        print("  角度太小，标定无效")
        return
    c["deg_per_s"] = round(abs(deg) / t, 2)
    save(c)
    print(f"\n  已写入：每秒转 {c['deg_per_s']:.1f} 度")
    print(f"  换算：转 90 度需要 {90 / c['deg_per_s']:.2f} 秒")


def do_show():
    c = load()
    print("当前标定：")
    print(f"  前进：速度 {c.get('calib_speed', 20)} 时每秒 {c['cm_per_s']:.1f} 厘米")
    print(f"        走 50cm → {50 / c['cm_per_s']:.1f}s    走 100cm → {100 / c['cm_per_s']:.1f}s    走 200cm → {200 / c['cm_per_s']:.1f}s")
    print(f"  转向：每秒 {c['deg_per_s']:.1f} 度")
    print(f"        转 45 度 → {45 / c['deg_per_s']:.2f}s    转 90 度 → {90 / c['deg_per_s']:.2f}s    转 180 度 → {180 / c['deg_per_s']:.2f}s")
    print(f"  时间余量：{c['margin'] * 100:.0f}%（走的时候会多给这么多时间）")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", nargs="?", default="show", choices=["fwd", "turn", "show", "speed"])
    ap.add_argument("value", nargs="?", default=None)
    ap.add_argument("--t", type=float, default=2.0)
    ap.add_argument("--speed", type=float, default=None)
    args = ap.parse_args()

    if args.what in ("show", "speed") and args.value is None:
        do_show()
        return
    if args.what == "speed":
        args.speed = float(args.value)

    c = load()
    speed = args.speed if args.speed is not None else c["speed"]

    if not os.path.exists(STEP):
        print(f"找不到 {STEP}")
        return 1
    if args.what == "fwd":
        do_fwd(args.t, speed)
    elif args.what == "turn":
        do_turn(args.t, speed)
    return 0


if __name__ == "__main__":
    sys.exit(main())
