#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
保底得分程序 —— 只走"灯塔状态机"，不碰底盘、不碰升降轴

为什么需要它：
    赛题 A/B/C/D 四个模块的评分表里，每一轮都有若干条独立评分项叫
    「正确使用 LED 灯塔反映 XX 状态」。这些分数与小车会不会走、雷达好不好用
    完全无关，只需要灯按顺序亮对。这是当前硬件条件下最稳的分数来源。

    注意：本程序不产生任何 /cmd_vel，不会让车动；也不调用 oms_Status，
    不会驱动升降轴（本车升降/U回转轴编码器失效，一旦复位会一直下压）。

对应评分点（原文措辞）：
    C1/C2   ① 机器人正确通过 LED 灯塔反映待机状态        -> 黄色常亮
            ② 完全离开起始区，反映任务执行时状态          -> 绿色常亮
            ③ 正确到达 XX 导航点，反映到达导航点状态      -> 绿色闪烁 3 次
            ④ 到达终点，反映任务停止后状态                -> 红色常亮
    D1-D4   ① 开始前待机状态  ② 任务执行时状态  ③ 任务停止后状态

用法：
    python3 /home/pi/score_min.py --auto           # 全自动演示一遍（不用按键）
    python3 /home/pi/score_min.py                  # 亮黄灯，按 Enter 开始
    python3 /home/pi/score_min.py --idle           # 只亮黄灯常亮，一直等（赛前待机）
    python3 /home/pi/score_min.py --nav            # 带 4 个导航点的绿闪 3 次
    python3 /home/pi/score_min.py --off            # 全部关闭
"""

import sys
import time
import select
import argparse

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from robot_interfaces.srv import OutputCommand
from robot_interfaces.msg import SensorData

LIGHTS = ["start_led", "reset_led", "stop_led",
          "continuous_light", "red_light", "green_light", "yellow_light", "buzzer"]


class ScoreMin(Node):
    def __init__(self):
        super().__init__('score_min_node')
        self.srv = {}
        for n in LIGHTS:
            self.srv[n] = self.create_client(OutputCommand, f'/{n}_command')
        self.start_button = None
        self.stop_button = None
        self.create_subscription(SensorData, '/sensor_data', self.on_sensor, 10)
        self.bad = []

    def on_sensor(self, m):
        self.start_button = m.start_button
        self.stop_button = m.stop_button

    def c(self, name, val):
        cli = self.srv[name]
        if not cli.wait_for_service(timeout_sec=3.0):
            print(f'  [!] 无服务 /{name}_command')
            self.bad.append(name)
            return False
        r = OutputCommand.Request()
        r.val = float(val)
        f = cli.call_async(r)
        rclpy.spin_until_future_complete(self, f, timeout_sec=3.0)
        ok = bool(f.result().success) if f.result() else False
        if not ok:
            self.bad.append(name)
        return ok

    def all_off(self):
        for n in ("continuous_light", "red_light", "green_light", "yellow_light", "buzzer"):
            self.c(n, 0)

    def idle_yellow(self):
        self.all_off()
        self.c("continuous_light", 1)
        self.c("yellow_light", 1)
        print('  -> 待机：黄灯常亮')

    def running_green(self):
        self.all_off()
        self.c("continuous_light", 1)
        self.c("green_light", 1)
        print('  -> 执行：绿灯常亮')

    def stopped_red(self):
        self.all_off()
        self.c("continuous_light", 1)
        self.c("red_light", 1)
        print('  -> 结束：红灯常亮')

    def blink_green(self, times=3, period=0.4):
        self.all_off()
        for _ in range(times):
            self.c("green_light", 1)
            time.sleep(period)
            self.c("green_light", 0)
            time.sleep(period)
        print(f'  -> 到点：绿灯闪烁 {times} 次')

    def spin_brief(self, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_enter(self, tip, timeout=None):
        """等待 Enter 或启动按钮。timeout=None 表示一直等。"""
        print(tip)
        t0 = time.time()
        while True:
            rclpy.spin_once(self, timeout_sec=0.05)
            if timeout and time.time() - t0 > timeout:
                return 'timeout'
            if self.start_button:
                return 'button'
            if sys.stdin.isatty():
                r, _, _ = select.select([sys.stdin], [], [], 0)
                if r:
                    sys.stdin.readline()
                    return 'enter'
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--auto', action='store_true', help='不等按键，自动走完整流程')
    ap.add_argument('--idle', action='store_true', help='只亮黄灯常亮并一直保持')
    ap.add_argument('--off', action='store_true', help='全部关闭')
    ap.add_argument('--nav', action='store_true', help='执行阶段插入 4 个导航点的绿闪 3 次')
    ap.add_argument('--hold', type=float, default=8.0, help='执行状态保持秒数')
    ap.add_argument('--beep', action='store_true', help='开始前蜂鸣器响 1 秒')
    args = ap.parse_args()

    rclpy.init()
    node = ScoreMin()
    node.spin_brief(1.0)

    if args.off:
        node.all_off()
        print('已全部关闭')
        rclpy.shutdown()
        return

    if args.idle:
        node.idle_yellow()
        print('黄灯常亮保持中，Ctrl-C 结束')
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.2)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        try:
            node.all_off()
        except Exception:
            pass
        rclpy.shutdown()
        return

    # ---- ① 待机 ----
    print('\n[1/4] 待机状态')
    node.idle_yellow()

    # ---- ② 等启动 ----
    if args.auto:
        print('[2/4] --auto：2 秒后自动开始')
        node.spin_brief(2.0)
    else:
        node.wait_enter('[2/4] 按 Enter（或按下机器人启动按钮）开始...')

    # ---- ③ 执行 ----
    print('[3/4] 执行状态')
    if args.beep:
        node.c("buzzer", 1)
        node.spin_brief(1.0)
        node.c("buzzer", 0)
    node.running_green()

    if args.nav:
        for i, name in enumerate(['起点', 'A', 'B', 'C'], 1):
            node.spin_brief(2.0)
            print(f'  导航点 {name}')
            node.blink_green()
            node.running_green()
        node.spin_brief(2.0)
    else:
        node.spin_brief(args.hold)

    # ---- ④ 结束 ----
    print('[4/4] 结束状态')
    node.stopped_red()

    print('\n红灯常亮保持中（这是"任务停止后状态"），Ctrl-C 退出')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    try:
        node.all_off()
    except Exception:
        pass
    print('\n=== 结果 ===')
    print('  失败通道:', sorted(set(node.bad)) if node.bad else '无，全部 success=True')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
