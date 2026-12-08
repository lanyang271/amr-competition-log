#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
run_task.py —— 比赛用板载任务运行器（按规则：按 Enter 才开始，之后人手不碰车和电脑）
=====================================================================================
为什么要有它：
  · 规则要求演示只能用「车上启动按钮」或「电脑 Enter」启动，演示中不能碰电脑和机器人。
  · 本车 start_button 恒为 True（不可靠），所以只能用 Enter。
  · 停车靠「客户端计时 + 取消」。如果程序跟着 SSH 一起被杀，车就不会停。
    所以本程序由 run_task.sh 以 setsid/nohup 独立运行在板上，SSH 断开也不受影响；
    「按 Enter」只是写一个 GO 标志文件，真正干活的是板上的进程。

工作流程
  ① 启动：黄灯常亮（待机），等待 GO 文件出现（run_task.sh 里按 Enter 会生成它）
  ② 收到开始：绿灯常亮（执行），按路线一步步走
  ③ 每到一个导航点：绿灯闪 3 次，然后回到绿灯常亮
  ④ 结束 / 中止：红灯常亮，保持到进程被结束

安全机制
  · STOP 文件出现（run_task.sh stop）→ 立刻取消当前动作并停车
  · SIGTERM / SIGINT / SIGHUP → 只置标志位，主循环看到后在 ROS 上下文还活着时取消动作
  · 单段最长 MAX_SEG 秒；整条路线最长 --max-total 秒
  · 任何异常退出都会先取消当前动作

直接用法（一般用 run_task.sh 包装，不用记这些）：
  python3 /home/pi/run_task.py --route D_return --dry   # 只打印计划，不动车
  python3 /home/pi/run_task.py --route C_demo           # 等 GO 文件
  python3 /home/pi/run_task.py --route C_demo --auto 3  # 3 秒倒计时自动开始（调试用）
"""
import argparse
import json
import math
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from robot_interfaces.action import ChassisCtrl
from robot_interfaces.srv import OutputCommand

CALIB_PATH = "/home/pi/drive_calib.json"
ROUTES_PATH = "/home/pi/routes.json"
TASK_DIR = "/home/pi/task"
GO_FILE = os.path.join(TASK_DIR, "GO")
STOP_FILE = os.path.join(TASK_DIR, "STOP")

DEF = {
    "speed": 20.0,        # 直行速度百分比
    "cm_per_s": 20.0,     # 直行速度下每秒走多少厘米（未标定的估计值）
    "deg_per_s": 45.0,    # 每秒转多少度（未标定的估计值）
    "turn_speed": 0.0,    # Rotate 模式速度（厂商传 0）
    "margin": 0.15,       # 时间余量
    "cm_per_rpm": 1.0,    # 四轮转速通道：每 1 转/分 每秒走多少厘米
}
MAX_SEG = 12.0            # 单段最长执行时间
LIGHTS = ["continuous_light", "red_light", "green_light", "yellow_light", "buzzer"]


def log(msg):
    print(time.strftime("[%H:%M:%S] ") + str(msg), flush=True)


def load_json(path, default):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return default


def save_json(path, obj):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2)


def wrap_deg(a):
    """把角度归到 (-180, 180]"""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def compile_route(steps, heading0=0.0):
    """把路线步骤编译成 [(kind, value, label), ...]
    kind: turn / move / wait / blink / led
    坐标系：起点位姿为原点，x 向前、y 向左，单位 cm；角度单位度，正=左转
    """
    plan = []
    x, y, h = 0.0, 0.0, heading0
    for raw in steps:
        bits = raw.split()
        if not bits:
            continue
        k = bits[0].lower()
        if k == "wp":
            tx, ty = float(bits[1]), float(bits[2])
            name = bits[3] if len(bits) > 3 else ""
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist > 0.5:
                target_h = math.degrees(math.atan2(dy, dx))
                dh = wrap_deg(target_h - h)
                if abs(dh) > 0.5:
                    plan.append(("turn", dh, f"转向 {name or '下一点'}"))
                plan.append(("move", dist, f"前往 {name or '点'}"))
                h = target_h
            x, y = tx, ty
            if name:
                plan.append(("blink", 3, name))
        elif k == "fwd":
            plan.append(("move", float(bits[1]), "前进"))
        elif k == "back":
            plan.append(("move", -float(bits[1]), "后退"))
        elif k == "turn":
            v = float(bits[1])
            plan.append(("turn", v, f"转 {v:+.0f} 度"))
            h = wrap_deg(h + v)
        elif k == "wait":
            plan.append(("wait", float(bits[1]), "等待"))
        elif k == "beep":
            plan.append(("wait", float(bits[1]) if len(bits) > 1 else 1.0, "蜂鸣"))
        elif k == "led":
            plan.append(("led", bits[1], "灯塔"))
        else:
            raise ValueError(f"看不懂这一段: {raw}")
    return plan


class Runner(Node):
    def __init__(self, calib, dry=False, use_led=True, channel="action"):
        super().__init__("run_task")
        self.calib = calib
        self.dry = dry
        self.use_led = use_led
        self.cli = ActionClient(self, ChassisCtrl, "chassis_ctrl")
        self.srv = {}
        for n in LIGHTS:
            self.srv[n] = self.create_client(OutputCommand, f"/{n}_command")
        # 备用通道：四个轮子的转速直接写入
        self.srv_wheel = {}
        for w in ("front_left", "front_right", "rear_left", "rear_right"):
            self.srv_wheel[w] = self.create_client(OutputCommand, f"/{w}_speed")
        self.channel = channel
        self.stop_flag = False
        self.signaled = False
        self.gh = None

    # ---------- 信号：只置标志位，不在这里关 ROS ----------
    def request_stop(self, signum, frame):
        self.stop_flag = True
        self.signaled = True
        log(f"!! 收到信号 {signum}，准备停车")

    def aborted(self):
        if self.stop_flag:
            return True
        if os.path.exists(STOP_FILE):
            log("!! 收到 STOP 标志，停车")
            self.stop_flag = True
            return True
        return False

    # ---------- 灯 ----------
    def light(self, name, val):
        if not self.use_led or self.dry:
            return
        cli = self.srv.get(name)
        if cli is None:
            return
        if not cli.wait_for_service(timeout_sec=0.5):
            return
        req = OutputCommand.Request()
        req.val = float(val)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=0.5)

    def lights_off(self):
        for n in LIGHTS:
            self.light(n, 0)

    def led_state(self, state):
        self.lights_off()
        self.light("continuous_light", 1)
        if state == "yellow":
            self.light("yellow_light", 1)
            log("灯塔：黄灯常亮（待机）")
        elif state == "green":
            self.light("green_light", 1)
            log("灯塔：绿灯常亮（执行）")
        elif state == "red":
            self.light("red_light", 1)
            log("灯塔：红灯常亮（停止）")
        else:
            log("灯塔：全灭")

    def led_blink(self, times=3, period=0.4):
        if not self.use_led or self.dry:
            log(f"灯塔：绿灯闪烁 {times} 次（空跑）")
            return
        self.lights_off()
        self.light("continuous_light", 1)
        for _ in range(times):
            if self.aborted():
                return
            self.light("green_light", 1)
            self.pump(period)
            self.light("green_light", 0)
            self.pump(period)

    # ---------- 底盘 ----------
    def ready(self, timeout=6.0):
        return self.cli.wait_for_server(timeout_sec=timeout)

    def pump(self, sec):
        """空转 ROS 事件 sec 秒，同时检查中止条件"""
        t0 = time.time()
        while time.time() - t0 < sec:
            if self.aborted():
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def cancel(self):
        if self.gh is None:
            return
        gh, self.gh = self.gh, None
        try:
            fut = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            log("  -- 已取消动作")
        except Exception as e:
            log(f"  !! 取消异常: {e}")

    def run_goal(self, mode, x, y, theta, speed, dur, label):
        """发目标，跑 dur 秒，然后取消。被中止时立即返回"""
        dur = min(float(dur), MAX_SEG)
        log(f"  -> {label}  dur={dur:.2f}s  "
            f"(mode={mode} x={x} y={y} theta={theta} speed={speed})")
        if self.dry:
            self.pump(min(dur, 0.2))
            return True
        if dur <= 0 or self.aborted():
            return False
        g = ChassisCtrl.Goal()
        g.move_mode = str(mode)
        g.target_x = float(x)
        g.target_y = float(y)
        g.target_theta = float(theta)
        g.speed = float(speed)
        fut = self.cli.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            log("  !! 目标被拒绝")
            return False
        self.gh = gh
        t0 = time.time()
        try:
            while time.time() - t0 < dur:
                if self.aborted():
                    break
                rclpy.spin_once(self, timeout_sec=0.05)
        finally:
            self.cancel()
        # 给服务器一点时间落地
        for _ in range(6):
            rclpy.spin_once(self, timeout_sec=0.05)
        return not self.aborted()

    def do_move(self, cm, speed):
        dur = abs(cm) / max(self.calib["cm_per_s"], 1e-6) * (1 + self.calib["margin"])
        if self.channel == "rpm":
            rpm = abs(cm) / max(self.calib["cm_per_rpm"], 1e-6)
            rpm = -rpm if cm < 0 else rpm
            log(f"  -> {'前进' if cm >= 0 else '后退'} {abs(cm):.0f}cm  dur={dur:.2f}s  (四轮转速 {rpm:+.1f})")
            if self.dry:
                return self.pump(0.2)
            ok = self.hold_wheels(dur, rpm)
            self.wheels_stop()
            return ok
        return self.run_goal("Straight2Point", abs(cm), 0.0, 0.0, speed, dur,
                             f"{'前进' if cm >= 0 else '后退'} {abs(cm):.0f}cm")

    def do_turn(self, deg):
        dur = abs(deg) / max(self.calib["deg_per_s"], 1e-6) * (1 + self.calib["margin"])
        if self.channel == "rpm":
            log(f"  -> 转 {deg:+.0f} 度  dur={dur:.2f}s  (四轮转速通道尚不支持原地转)")
            return True
        return self.run_goal("Rotate", 0.0, 0.0, deg, self.calib["turn_speed"], dur,
                             f"转 {deg:+.0f} 度")

    # ---------- 另一种做法：四个轮子直接写转速（不经底盘算法） ----------
    def wheel_speed(self, val):
        """同时给四个轮子写相同的目标转速，val 单位 rpm，可为负"""
        if self.dry:
            return
        for w in ("front_left", "front_right", "rear_left", "rear_right"):
            cli = self.srv_wheel.get(w)
            if cli is None or not cli.service_is_ready():
                continue
            req = OutputCommand.Request()
            req.val = float(val)
            cli.call_async(req)
        # 让服务请求有机会发出去
        for _ in range(4):
            rclpy.spin_once(self, timeout_sec=0.05)

    def wheels_stop(self):
        self.wheel_speed(0.0)
        self.wheel_speed(0.0)

    def hold_wheels(self, sec, val):
        """持续设定转速 sec 秒，中途检查中止"""
        t0 = time.time()
        while time.time() - t0 < sec:
            if self.aborted():
                return False
            self.wheel_speed(val)
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    # ---------- 整条路线 ----------
    def run_plan(self, plan, speed, max_total):
        t_begin = time.time()
        for i, (kind, val, label) in enumerate(plan, 1):
            if self.aborted():
                break
            if time.time() - t_begin > max_total:
                log(f"!! 超过整条路线时限 {max_total:.0f}s，停车")
                self.stop_flag = True
                break
            log(f"[{i}/{len(plan)}] {label}")
            if kind == "move":
                self.do_move(val, speed)
                self.pump(0.4)
            elif kind == "turn":
                self.do_turn(val)
                self.pump(0.4)
            elif kind == "wait":
                if label == "蜂鸣":
                    self.light("buzzer", 1)
                    self.pump(val)
                    self.light("buzzer", 0)
                else:
                    self.pump(val)
            elif kind == "blink":
                self.led_blink(int(val))
                self.led_state("green")
            elif kind == "led":
                self.led_state(str(val))
        return not self.stop_flag

    def wait_go(self, timeout):
        """等待 GO 文件。返回 'go' / 'timeout' / 'abort'"""
        t0 = time.time()
        while True:
            if self.aborted():
                return "abort"
            if os.path.exists(GO_FILE):
                try:
                    os.remove(GO_FILE)
                except Exception:
                    pass
                return "go"
            if timeout and time.time() - t0 > timeout:
                return "timeout"
            rclpy.spin_once(self, timeout_sec=0.1)


def print_plan(plan, calib, speed):
    total = 0.0
    log("---- 编译后的动作计划（空跑，不动车）----")
    for i, (kind, val, label) in enumerate(plan, 1):
        if kind == "move":
            d = abs(val) / max(calib["cm_per_s"], 1e-6) * (1 + calib["margin"])
            total += d
            log(f"  {i:2d}. 前进/后退 {val:+.0f}cm  约 {d:.1f}s")
        elif kind == "turn":
            d = abs(val) / max(calib["deg_per_s"], 1e-6) * (1 + calib["margin"])
            total += d
            log(f"  {i:2d}. 转向 {val:+.1f} 度  约 {d:.1f}s")
        elif kind == "wait":
            total += val
            log(f"  {i:2d}. {label} {val:.1f}s")
        else:
            log(f"  {i:2d}. {label} {val}")
    log(f"---- 预计运动+等待总时长约 {total:.1f}s（速度 {speed}，未标定则仅供量级参考）----")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", required=True, help="routes.json 里的路线名，或直接给步骤字符串")
    ap.add_argument("--speed", type=float, default=None, help="直行速度百分比，默认用标定值")
    ap.add_argument("--dry", action="store_true", help="只打印计划，不发任何动作")
    ap.add_argument("--auto", type=float, default=None,
                    help="不等 Enter，N 秒倒计时后自动开始（仅调试用）")
    ap.add_argument("--go-wait", type=float, default=900.0,
                    help="等待开始信号的最长秒数，超时则红灯结束")
    ap.add_argument("--max-total", type=float, default=150.0, help="整条路线最长执行秒数")
    ap.add_argument("--no-led", action="store_true", help="不操作灯塔")
    ap.add_argument("--channel", default="action", choices=["action", "rpm"],
                    help="action=走底盘高层接口；rpm=四个轮子直接写转速")
    ap.add_argument("--hold-end", type=float, default=600.0,
                    help="任务结束后红灯保持多少秒，默认 600")
    ap.add_argument("--heading0", type=float, default=0.0,
                    help="车头相对路线坐标系的初始朝向（度，正=左偏），默认 0")
    args = ap.parse_args()

    routes = load_json(ROUTES_PATH, {})
    steps = None
    if args.route in routes:
        steps = routes[args.route].get("steps", [])
    elif any(ch.isdigit() for ch in args.route) and " " in args.route:
        steps = [s.strip() for s in args.route.split(",")]
    else:
        log(f"!! 找不到路线 {args.route}，可用: {list(routes)}")
        return 2

    calib = dict(DEF)
    calib.update(load_json(CALIB_PATH, {}))
    speed = args.speed if args.speed is not None else calib["speed"]

    try:
        plan = compile_route(steps, args.heading0)
    except Exception as e:
        log(f"!! 路线有误: {e}")
        return 2

    print_plan(plan, calib, speed)
    if args.dry:
        return 0

    os.makedirs(TASK_DIR, exist_ok=True)
    for f in (GO_FILE, STOP_FILE):
        if os.path.exists(f):
            os.remove(f)
    with open(os.path.join(TASK_DIR, "pid"), "w") as f:
        f.write(str(os.getpid()))

    rclpy.init()
    node = Runner(calib, dry=False, use_led=not args.no_led, channel=args.channel)
    # 信号处理必须在 rclpy.init 之后立刻接管：只置标志位，由主循环在上下文有效时取消动作
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, node.request_stop)

    ok = False
    try:
        if not node.ready():
            log("!! chassis_ctrl 不可用：底层没启动？")
            return 3
        node.led_state("yellow")
        if args.auto is not None:
            log(f"--auto：{args.auto:.0f} 秒后自动开始")
            r = "go" if node.pump(args.auto) else "abort"
        else:
            log("等待开始信号：在电脑上按 Enter（run_task.sh 会写 GO 文件）")
            r = node.wait_go(args.go_wait)
        if r == "go":
            node.led_state("green")
            ok = node.run_plan(plan, speed, args.max_total)
        elif r == "timeout":
            log("!! 等待开始超时")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cancel()
        try:
            node.wheels_stop()
        except Exception:
            pass
        try:
            node.led_state("red")
            log("=== 任务结束（红灯常亮）===")
            # 红灯保持到超时（run_task.sh end 可提前结束），让裁判看清结束状态
            node.stop_flag = False
            for _ in range(5):
                if not os.path.exists(STOP_FILE):
                    break
                try:
                    os.remove(STOP_FILE)
                except Exception:
                    pass
                time.sleep(0.1)
            t0 = time.time()
            # 被信号结束（run_task.sh end）时亮完红灯就直接退出，不再保持
            hold = 0.0 if node.signaled else args.hold_end
            while time.time() - t0 < hold and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.2)
            node.lights_off()
        except Exception as e:
            log(f"!! 收尾异常: {e}")
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
