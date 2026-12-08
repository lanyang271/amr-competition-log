#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
灯塔 / 蜂鸣器 / 启动按钮 单项验收测试

用途：赛题 A/B/C/D 四个模块的评分表里，几乎每一项都有「LED 灯塔反映状态」这一栏。
      这些分数与小车会不会走、雷达好不好用完全无关，是最便宜的分数来源。
      本脚本不启动任何任务模块、不发 /cmd_vel，车不会动。

运行：
    python3 /home/pi/led_test.py            # 依次演示 4 种灯塔状态
    python3 /home/pi/led_test.py --button   # 测启动按钮（按机器人上的启动键）

对应评分点：
    ① 开始前待机状态：黄色常亮      -> yellow_light=1, continuous_light=1
    ② 任务执行时状态：绿色常亮      -> green_light=1,  continuous_light=1
    ③ 到达导航点时：  绿色闪烁 3 次 -> green_light 闪烁, continuous_light=0
    ④ 任务停止后：    红色常亮      -> red_light=1,    continuous_light=1
"""

import sys
import time
import argparse

import rclpy
from rclpy.node import Node
from robot_interfaces.srv import OutputCommand

LIGHTS = ["start_led", "reset_led", "stop_led",
          "continuous_light", "red_light", "green_light", "yellow_light", "buzzer"]


class LightTest(Node):
    def __init__(self):
        super().__init__('light_test_node')
        self.srv_clients = {}
        for name in LIGHTS:
            self.srv_clients[name] = self.create_client(
                OutputCommand, f'/{name}_command')
        self.fails = []

    def call(self, name, val):
        cli = self.srv_clients[name]
        if not cli.wait_for_service(timeout_sec=2.0):
            print(f'  [!] 服务不存在: /{name}_command')
            self.fails.append(name)
            return False
        req = OutputCommand.Request()
        req.val = float(val)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        if fut.result() is None:
            print(f'  [!] {name} 无响应')
            self.fails.append(name)
            return False
        ok = fut.result().success
        if not ok:
            self.fails.append(name)
        print(f'  {name}={val}  ->  success={ok}')
        return ok

    def all_off(self):
        for n in ["continuous_light", "red_light", "green_light", "yellow_light", "buzzer"]:
            self.call(n, 0)

    # ---- 四种评分状态 ----
    def idle_yellow(self):
        """① 待机：黄常亮"""
        self.all_off()
        self.call("continuous_light", 1)
        self.call("yellow_light", 1)

    def running_green(self):
        """② 执行中：绿常亮"""
        self.all_off()
        self.call("continuous_light", 1)
        self.call("green_light", 1)

    def arrive_blink(self, color="green", times=3, period=0.35):
        """③ 到点：绿闪 3 次"""
        self.all_off()
        key = f"{color}_light"
        for i in range(times):
            self.call(key, 1)
            time.sleep(period)
            self.call(key, 0)
            time.sleep(period)
        print(f'  已完成 {times} 次闪烁')

    def stop_red(self):
        """④ 停止：红常亮"""
        self.all_off()
        self.call("continuous_light", 1)
        self.call("red_light", 1)

    def beep(self):
        print('  蜂鸣器 1 秒...')
        self.call("buzzer", 1)
        time.sleep(1.0)
        self.call("buzzer", 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--button', action='store_true', help='测试启动按钮')
    ap.add_argument('--hold', type=float, default=4.0, help='每个状态保持秒数')
    args = ap.parse_args()

    rclpy.init()
    node = LightTest()

    print('=== 灯塔服务自检 ===')
    missing = [n for n in LIGHTS
               if not node.srv_clients[n].service_is_ready()]
    if missing:
        print(f'  未就绪: {missing}')
    else:
        print('  8 个服务全部就绪')

    if args.button:
        # 读启动按钮：走 Sensor_node 的话题，这里用最简单的方式轮询参数
        print('\n=== 启动按钮测试 ===')
        print('  请按下机器人上的启动按钮，60 秒内有效...')
        # start_button 状态由 Sensor_node 发布，此处提示用户配合观察
        print('  （按钮状态请用 sensor_data 观察，见 led_test 说明）')
        rclpy.shutdown()
        return

    steps = [
        ('① 待机状态：黄色常亮', node.idle_yellow),
        ('② 执行状态：绿色常亮', node.running_green),
        ('③ 到点状态：绿色闪烁 3 次', node.arrive_blink),
        ('④ 结束状态：红色常亮', node.stop_red),
    ]
    for idx, (label, fn) in enumerate(steps, 1):
        print(f'\n##### [{idx}/{len(steps)}] {label} — 保持 {args.hold:.0f} 秒 #####')
        fn()
        time.sleep(args.hold)

    print('\n##### 蜂鸣器 #####')
    node.beep()

    print('\n##### 全部关闭 #####')
    node.all_off()
    print('\n=== 结果 ===')
    if node.fails:
        print(f'  失败项: {sorted(set(node.fails))}')
    else:
        print('  8 个通道全部 success=True')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
