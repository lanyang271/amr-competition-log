#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
step.py —— 手动一步一步走：走一段、停、再走一段
=================================================
这是不依赖导航、不依赖雷达、不依赖编码器的开环方案：
  只按「时间 × 标定系数」换算成"走多远 / 转多少度"，走完立刻取消动作。

两种驱动通道（用 --channel 选）：
  action  走底盘高层接口 /chassis_ctrl（能自动停、能原地转）
  rpm     直接给四个轮子写转速（底盘算法不走时用这个）

用法
------------------------------------------------------------
  # 走一小段，最常用
  python3 /home/pi/step.py fwd 50                 # 前进 50cm
  python3 /home/pi/step.py back 30                # 后退 30cm
  python3 /home/pi/step.py turn 90                # 左转 90 度（负=右转）
  python3 /home/pi/step.py fwd 100 --speed 15     # 慢速前进 100cm

  # 连续动作（一条命令走完整条路线）
  python3 /home/pi/step.py seq "fwd 50, wait 1, turn -90, fwd 30"
  python3 /home/pi/step.py seq "fwd 50, turn 90" --channel rpm

  # 直接用时间（不信标定时用这个，量的就是秒）
  python3 /home/pi/step.py time 2.0               # 前进 2 秒
  python3 /home/pi/step.py time -1.5 --channel rpm   # 后退 1.5 秒

  # 标定
  python3 /home/pi/step.py calib-fwd --t 2        # 走 2 秒，量出实际距离
  python3 /home/pi/step.py calib-set --cm 40 --t 2
  python3 /home/pi/step.py calib-turn --t 2
  python3 /home/pi/step.py calib-set --deg 60 --t 2
  python3 /home/pi/step.py calib-show

安全
  · 每一段都有时间上限（默认 6 秒，最长 12 秒），到点自动取消
  · Ctrl-C 或 kill 都会先取消动作再退出
  · 建议配合 run_task.sh / drive.py 一起用，标定文件同一个
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from robot_interfaces.action import ChassisCtrl
from robot_interfaces.srv import OutputCommand

CALIB_PATH = "/home/pi/drive_calib.json"
WHEELS = ("front_left", "front_right", "rear_left", "rear_right")
DEF = {
    "speed": 20.0,
    "cm_per_s": 20.0,
    "deg_per_s": 45.0,
    "turn_speed": 0.0,
    "margin": 0.15,
    "cm_per_rpm": 1.0,
    "calib_speed": 20.0,   # 标定时用的速度，换速度按比例换算
}
MAX_SEG = 12.0
DEFAULT_SEG = 6.0


def log(msg):
    print(time.strftime("[%H:%M:%S] ") + str(msg), flush=True)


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
    log(f"标定已保存 -> {CALIB_PATH}")
    log(json.dumps(c, ensure_ascii=False, indent=2))


class Stepper(Node):
    def __init__(self, calib, channel="action"):
        super().__init__("step")
        self.calib = calib
        self.channel = channel
        self.cli = ActionClient(self, ChassisCtrl, "chassis_ctrl")
        self.wheel = {}
        for w in WHEELS:
            self.wheel[w] = self.create_client(OutputCommand, f"/{w}_speed")
        # pwm 通道：直接给电机占空比，是这台车上唯一实测能动的通道
        self.pwm = {}
        for w in WHEELS:
            self.pwm[w] = self.create_client(OutputCommand, f"/{w}_motor_pwm")
        self.rotary = self.create_client(OutputCommand, "/rotary_motor_command")
        self.gh = None
        self.stop = False

    # ---- 停车 ----
    def on_signal(self, signum, frame):
        self.stop = True

    def cancel(self):
        if self.gh is None:
            return
        gh, self.gh = self.gh, None
        try:
            fut = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            log("  -- 已取消动作")
        except Exception as e:
            log(f"  !! 取消异常: {e}")

    def set_wheels(self, val):
        for w in WHEELS:
            c = self.wheel.get(w)
            if c is None or not c.service_is_ready():
                continue
            req = OutputCommand.Request()
            req.val = float(val)
            c.call_async(req)
        for _ in range(4):
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_for(self, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            if self.stop:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    # ---- 一个动作 ----
    def run(self, mode, x, y, theta, speed, dur, label):
        dur = min(max(float(dur), 0.0), MAX_SEG)
        log(f"  -> {label}  {dur:.2f}s  (mode={mode} x={x} y={y} theta={theta} speed={speed})")
        if dur <= 0:
            return True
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
            log("  !! 目标被拒绝，等 1 秒重试一次")
            self.spin_for(1.0)
            if not self.cli.wait_for_server(timeout_sec=3.0):
                return False
            fut = self.cli.send_goal_async(g)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            gh = fut.result()
            if gh is None or not gh.accepted:
                log("  !! 目标再次被拒绝，放弃这一段")
                return False
        self.gh = gh
        try:
            ok = self.spin_for(dur)
        finally:
            self.cancel()
        for _ in range(6):
            rclpy.spin_once(self, timeout_sec=0.05)
        return ok

    def cm_per_s(self, speed):
        """标定值是在标定速度下测得的，换速度按比例换算"""
        base = self.calib.get("calib_speed", self.calib["speed"]) or 20.0
        v = self.calib["cm_per_s"] * (speed / base)
        return max(v, 1e-6)

    def set_pwm(self, val):
        """四轮同时给占空比 val（百分比）。val 正=前进。"""
        for w in WHEELS:
            c = self.pwm.get(w)
            if c is None or not c.service_is_ready():
                continue
            req = OutputCommand.Request()
            req.val = float(val)
            c.call_async(req)
        for _ in range(4):
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop_rotary(self):
        """把转盘目标速度压成 0，减轻接通电时的连带转动"""
        for _ in range(2):
            if self.rotary.service_is_ready():
                req = OutputCommand.Request()
                req.val = 0.0
                self.rotary.call_async(req)
            rclpy.spin_once(self, timeout_sec=0.02)

    def move_pwm(self, cm, duty):
        """按占空比走一段：时间 = 距离 / 每秒厘米，走完立刻归零"""
        cps = self.cm_per_s(duty)
        dur = abs(cm) / cps * (1 + self.calib["margin"])
        dur = min(dur, DEFAULT_SEG * 2)
        d = duty if cm >= 0 else -duty
        log(f"  -> {'前进' if cm >= 0 else '后退'} {abs(cm):.0f}cm  {dur:.2f}s  (四轮占空比 {d:+.0f}%)")
        self.stop_rotary()
        try:
            t0 = time.time()
            while time.time() - t0 < dur and not self.stop:
                self.set_pwm(d)
                rclpy.spin_once(self, timeout_sec=0.1)
        finally:
            self.set_pwm(0.0)
            self.set_pwm(0.0)
        return not self.stop

    def move(self, cm, speed):
        if self.channel == "pwm":
            return self.move_pwm(cm, self.calib.get("pwm_duty", 50.0))
        dur = abs(cm) / self.cm_per_s(speed) * (1 + self.calib["margin"])
        dur = min(dur, DEFAULT_SEG * 2)
        if self.channel == "rpm":
            rpm = abs(cm) / max(self.calib["cm_per_rpm"], 1e-6)
            rpm = -rpm if cm < 0 else rpm
            log(f"  -> {'前进' if cm >= 0 else '后退'} {abs(cm):.0f}cm  {dur:.2f}s  (四轮 {rpm:+.1f})")
            t0 = time.time()
            while time.time() - t0 < dur and not self.stop:
                self.set_wheels(rpm)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.set_wheels(0.0)
            self.set_wheels(0.0)
            return not self.stop
        return self.run("Straight2Point", abs(cm), 0.0, 0.0, speed, dur,
                        f"{'前进' if cm >= 0 else '后退'} {abs(cm):.0f}cm")

    def turn(self, deg):
        dur = abs(deg) / max(self.calib["deg_per_s"], 1e-6) * (1 + self.calib["margin"])
        if self.channel == "rpm":
            log("  !! rpm 通道不支持原地转，请用 --channel action")
            return False
        return self.run("Rotate", 0.0, 0.0, deg, self.calib["turn_speed"], dur,
                        f"转 {deg:+.0f} 度")

    def by_time(self, sec):
        """按时间直走，正=前 负=后"""
        if self.channel == "pwm":
            d = self.calib.get("pwm_duty", 50.0)
            d = d if sec >= 0 else -d
            log(f"  -> {'前进' if sec >= 0 else '后退'} {abs(sec):.2f}s (四轮占空比 {d:+.0f}%)")
            self.stop_rotary()
            try:
                t0 = time.time()
                while time.time() - t0 < min(abs(sec), MAX_SEG) and not self.stop:
                    self.set_pwm(d)
                    rclpy.spin_once(self, timeout_sec=0.1)
            finally:
                self.set_pwm(0.0)
                self.set_pwm(0.0)
            return not self.stop
        if self.channel == "rpm":
            val = 15.0 if sec >= 0 else -15.0
            log(f"  -> {'前进' if sec >= 0 else '后退'} {abs(sec):.2f}s (四轮 {val:+.1f})")
            t0 = time.time()
            while time.time() - t0 < min(abs(sec), MAX_SEG) and not self.stop:
                self.set_wheels(val)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.set_wheels(0.0)
            self.set_wheels(0.0)
            return not self.stop
        return self.run("Straight2Point", 999.0, 0.0, 0.0, self.calib["speed"], sec,
                        f"{'前进' if sec >= 0 else '后退'} {abs(sec):.2f}s")


def parse_seq(text):
    out = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        b = part.split()
        if len(b) < 2:
            raise ValueError(f"看不懂这一段: {part}")
        out.append((b[0].lower(), float(b[1])))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", nargs="?", default="help")
    ap.add_argument("value", nargs="?", default=None)
    ap.add_argument("--speed", type=float, default=None)
    ap.add_argument("--channel", default="pwm", choices=["action", "rpm", "pwm"])
    ap.add_argument("--t", type=float, default=2.0)
    ap.add_argument("--cm", type=float, default=None)
    ap.add_argument("--deg", type=float, default=None)
    ap.add_argument("--steps", default=None, help='例如 "fwd 50, turn 90"')
    args = ap.parse_args()

    calib = load_calib()
    speed = args.speed if args.speed is not None else calib["speed"]

    if args.cmd in ("help", "-h", "--help"):
        print(__doc__)
        return 0
    if args.cmd == "calib-show":
        print(json.dumps(calib, ensure_ascii=False, indent=2))
        return 0
    if args.cmd == "calib-set":
        if args.cm is None and args.deg is None:
            print("!! 需要 --cm 或 --deg")
            return 2
        if args.cm is not None:
            calib["cm_per_s"] = round(args.cm / args.t, 2)
            calib["calib_speed"] = float(args.speed if args.speed is not None else calib["speed"])
            log(f"cm_per_s = {calib['cm_per_s']}（标定速度 {calib['calib_speed']}，{args.cm}cm / {args.t}s）")
            log(f"即：速度 {calib['calib_speed']} 时每秒约 {calib['cm_per_s']:.1f} 厘米")
        if args.deg is not None:
            calib["deg_per_s"] = round(args.deg / args.t, 2)
            log(f"deg_per_s = {calib['deg_per_s']}  （{args.deg}度 / {args.t}s）")
        save_calib(calib)
        return 0

    rclpy.init()
    node = Stepper(calib, args.channel)
    for sig in ("SIGINT", "SIGTERM"):
        try:
            import signal as _s
            _s.signal(getattr(_s, sig), node.on_signal)
        except Exception:
            pass

    try:
        if args.channel == "action":
            if not node.cli.wait_for_server(timeout_sec=8.0):
                log("!! chassis_ctrl 不可用（底层没启动？）")
                return 3
            node.spin_for(0.5)
        if args.cmd in ("fwd", "back"):
            if args.value is None:
                print("!! 需要距离，例如 fwd 50")
                return 2
            cm = float(args.value) if args.cmd == "fwd" else -float(args.value)
            log(f"执行：{args.cmd} {abs(cm):.0f}cm")
            node.move(cm, speed)
        elif args.cmd == "turn":
            if args.value is None:
                print("!! 需要角度，例如 turn 90")
                return 2
            log(f"执行：turn {args.value}")
            node.turn(float(args.value))
        elif args.cmd == "time":
            if args.value is None:
                print("!! 需要秒数，例如 time 2.0")
                return 2
            node.by_time(float(args.value))
        elif args.cmd == "seq":
            text = args.value or args.steps
            if not text:
                print('!! 例如 seq "fwd 50, wait 1, turn -90, fwd 30"')
                return 2
            for kind, val in parse_seq(text):
                if node.stop:
                    break
                if kind in ("fwd", "back"):
                    node.move(val if kind == "fwd" else -val, speed)
                elif kind == "turn":
                    node.turn(val)
                elif kind == "time":
                    node.by_time(val)
                elif kind == "wait":
                    log(f"  -> 等待 {val:.1f}s")
                    node.spin_for(val)
                else:
                    log(f"  ?? 跳过未知动作: {kind}")
                node.spin_for(0.4)
        elif args.cmd == "rotate-time":
            # 按秒原地转，用于转向标定：duration 秒后取消
            sec = float(args.value) if args.value is not None else 2.0
            log(f"原地转 {sec} 秒（用于标定角度）")
            node.run("Rotate", 0.0, 0.0, 999.0, calib["turn_speed"], sec, "按时间转")
        elif args.cmd == "stop":
            log("发停车：取消动作 + 四轮归零")
            node.cancel()
            node.set_wheels(0.0)
            node.set_wheels(0.0)
            log("已发停车")
        elif args.cmd == "check":
            # 自检：底层是否就绪、动作是否被接受，走 0.5 秒验证
            log("自检：发 0.5 秒前进，看车有没有动")
            node.run("Straight2Point", 999.0, 0.0, 0.0, speed, 0.5, "自检")
            log("自检结束")
        elif args.cmd == "calib-fwd":
            log("=" * 52)
            log(f"标定前进：速度 {speed}，走 {args.t} 秒")
            log("现在开始，走完请用卷尺量「起点到终点」的直线距离")
            log("=" * 52)
            node.run("Straight2Point", 999.0, 0.0, 0.0, speed, args.t, "标定前进")
            log("")
            log(f"量到距离后执行：")
            log(f"  /home/pi/step.sh calib-set --cm <厘米数> --t {args.t} --speed {speed}")
            log("（不带 --speed 会按默认 20 记录，实际速度不同就加上）")
        elif args.cmd == "calib-turn":
            log("=" * 52)
            log(f"标定转向：转 {args.t} 秒（正=左转）")
            log("走完请量车头转过的角度，量不到就用手机指南针或看地面标记")
            log("=" * 52)
            node.run("Rotate", 0.0, 0.0, 999.0, calib["turn_speed"], args.t, "标定转向")
            log("")
            log(f"量到角度后执行：")
            log(f"  /home/pi/step.sh calib-set --deg <度数> --t {args.t}")
        else:
            print(__doc__)
            return 2
    except (KeyboardInterrupt, ExternalShutdownException):
        log("中断")
    finally:
        try:
            node.cancel()
            node.set_wheels(0.0)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
