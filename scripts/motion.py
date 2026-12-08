#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
小车运动控制脚本（可自行编辑）
================================

两种用法：

1) 命令行快速试动作（不用改文件）
     python3 motion.py forward 2        # 前进 2 秒
     python3 motion.py back 1.5         # 后退 1.5 秒
     python3 motion.py left 1           # 左转 1 秒
     python3 motion.py right 1          # 右转 1 秒
     python3 motion.py stop             # 立即停车
     python3 motion.py forward 2 --speed 0.25   # 自定义速度

2) 编辑下面的 MOVES 列表，跑一整段编排好的动作
     python3 motion.py                  # 按 MOVES 顺序执行
     python3 motion.py seq              # 同上（显式写法）

安全说明：
  底盘前面有 cmd_vel_watchdog（看门狗）安全层：
    - 超过 0.4 秒收不到新指令 → 自动下发零速
    - 线速度硬上限 0.5 m/s，角速度硬上限 1.0 rad/s

  但实测发现一个关键问题：把 /cmd_vel 置零后，twist_subscriber 并不会把
  零速真正下发给电机，车会保持最后一次非零速度继续动（"显示已停车但还在走"）。
  所以本脚本停车时做两层：
    1) /cmd_vel 持续零速（让安全层状态正确）
    2) 直接调用 /<轮子>_motor_command 把四个电机置 0（这一步才真停）
  紧急停车可单独跑：python3 /home/pi/hard_stop.py

  但软件保险不是万能的：真机测试必须有人在场，手能碰到硬件急停/断电开关。

必须用 root 运行（底层是 root 启动的，DDS 跨用户看不到 /cmd_vel）：
  sudo -E env "PATH=$PATH" "PYTHONPATH=$PYTHONPATH" AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH \
    LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib:$LD_LIBRARY_PATH \
    python3 /home/pi/motion.py forward 2
"""

import sys
import time
import argparse

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# 电机直控服务（真正能让车停下来的通道，见 hard_stop_wheels 说明）
try:
    from robot_interfaces.srv import OutputCommand
    MOTOR_SRV_OK = True
except ImportError:
    OutputCommand = None
    MOTOR_SRV_OK = False

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']

# ======================== 在这里编辑动作 ========================
# 每项 = (前进速度 m/s, 转向角速度 rad/s, 持续时间 秒)
#   前进/后退：x > 0 前进，x < 0 后退
#   左/右转  ：z > 0 左转，z < 0 右转
#   纯平移   ：z = 0
#   停车     ：x = 0, z = 0
MOVES = [
    (0.15, 0.0, 2.0),     # 前进 0.15 m/s，2 秒
    (0.0, 0.0, 1.0),      # 停 1 秒
    (0.0, 0.30, 1.5),     # 原地左转，1.5 秒
    (0.0, 0.0, 1.0),      # 停
    (0.0, -0.30, 1.5),    # 原地右转，1.5 秒
    (0.0, 0.0, 1.0),      # 停
    (-0.15, 0.0, 2.0),    # 后退，2 秒
    (0.0, 0.0, 0.5),      # 停
]
# ================================================================

# 默认速度（改这里调整命令行模式的速度）
DEFAULT_SPEED = 0.15   # m/s，前进/后退
DEFAULT_TURN = 0.30    # rad/s，转向

RATE = 20.0            # 指令发布频率 Hz
ZERO_HOLD = 1.5        # 秒，动作结束后持续发零速的时间（不要改小）

# 安全层硬上限（超过会被看门狗钳制，这里提前挡掉）
MAX_LINEAR = 0.50
MAX_ANGULAR = 1.00


class Mover(Node):
    def __init__(self):
        super().__init__('motion_script')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.srv_clients = {}
        if MOTOR_SRV_OK:
            for w in WHEELS:
                self.srv_clients[w] = self.create_client(
                    OutputCommand, f'/{w}_motor_command')

    def send(self, vx, vz):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(vz)
        self.pub.publish(t)

    def stop(self, frames=8):
        """补发零速（短促）：必须配合 spin，否则消息可能发不出去（老版本踩过的坑）"""
        for _ in range(frames):
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

    def hold_zero(self, seconds=None):
        """
        持续发零速一段时间。
        单发几帧零速不够保险（实测出现过底盘仍继续走），
        这里保持一段时间的连续零速，给底盘足够的处理时间。
        """
        if seconds is None:
            seconds = ZERO_HOLD
        period = 1.0 / RATE
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=period)

    def hard_stop_wheels(self, rounds=2):
        """
        直接把四个轮子电机的目标速度置 0（绕过 /cmd_vel 链路）。

        为什么必须这么做：
          实测发现 /cmd_vel 发零速时，twist_subscriber 并不会把零速下发给电机
          （它既没有发布者也没有服务客户端，零速疑似被内部死区丢弃）。
          结果就是：终端显示"已停车"，电机却保持最后一次非零速度继续转。
          只有直接调用 /<轮子>_motor_command 把 val 置 0，轮子才会真正停下。
        """
        if not MOTOR_SRV_OK:
            self.get_logger().error(
                'robot_interfaces 未导入，无法硬停车；请确认已 source /opt/ros/humble/setup.bash')
            return False

        avail = []
        for w, cli in self.srv_clients.items():
            if cli.wait_for_service(timeout_sec=1.5):
                avail.append((w, cli))
            else:
                self.get_logger().warn(f'/{w}_motor_command 不可用')
        if not avail:
            self.get_logger().error('四个电机命令服务都不可用，无法硬停车')
            return False

        ok_all = True
        for i in range(rounds):
            for w, cli in avail:
                req = OutputCommand.Request()
                req.val = 0.0
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
                res = fut.result()
                if i == 0:
                    ok = bool(res.success) if res is not None else False
                    if not ok:
                        ok_all = False
                        self.get_logger().warn(f'{w} 电机置零返回失败')
            rclpy.spin_once(self, timeout_sec=0.05)
        return ok_all

    def full_stop(self, seconds=None):
        """
        完整停车（两层）：
          1) 持续发 /cmd_vel 零速 —— 让安全层状态正确，/cmd_vel_safe 归零
          2) 直接给四个电机下 0   —— 这一步才真正让轮子停
        """
        self.hold_zero(seconds)
        self.hard_stop_wheels()

    def run_segment(self, vx, vz, dur, label='', stop_after=True):
        """持续发布 (vx, vz) 共 dur 秒，用单调时钟计时保证时长准确"""
        period = 1.0 / RATE
        start = time.monotonic()
        while time.monotonic() - start < dur:
            self.send(vx, vz)
            rclpy.spin_once(node=self, timeout_sec=period)
        if stop_after:
            self.full_stop()
        if label:
            tail = '，已停车（电机已置零）' if stop_after else '（接下一段）'
            self.get_logger().info(f'{label} 完成 ({dur:.2f}s){tail}')

    def run_steps(self, text):
        """
        连续动作：一句话写完一整套，中间不停车，只在最后停一次。

        格式（逗号分隔，也可用分号）：
            "forward 2, back 1.5, left 1, right 1"
            "forward 2 0.1, left 1 0.4"      # 每段可再跟一个速度值
        支持的动作：forward / back / left / right / stop
        stop 段 = 原地停多少秒（不停电机，只发零速等待）
        """
        plan = []
        for part in text.replace(';', ',').split(','):
            part = part.strip()
            if not part:
                continue
            toks = part.split()
            act = toks[0].lower()
            try:
                dur = float(toks[1]) if len(toks) > 1 else 2.0
                spd = float(toks[2]) if len(toks) > 2 else None
            except ValueError:
                raise ValueError(f'第 "{part}" 段参数不是数字')

            if act == 'forward':
                plan.append((spd if spd is not None else DEFAULT_SPEED, 0.0, dur, '前进'))
            elif act == 'back':
                plan.append((-(spd if spd is not None else DEFAULT_SPEED), 0.0, dur, '后退'))
            elif act == 'left':
                plan.append((0.0, spd if spd is not None else DEFAULT_TURN, dur, '左转'))
            elif act == 'right':
                plan.append((0.0, -(spd if spd is not None else DEFAULT_TURN), dur, '右转'))
            elif act == 'stop':
                plan.append((0.0, 0.0, dur, '停止'))
            else:
                raise ValueError(f'未知动作 "{act}"，可用 forward/back/left/right/stop')

        if not plan:
            self.get_logger().error('连续动作列表为空')
            return

        self.get_logger().info(f'连续动作共 {len(plan)} 段：{text}')
        for i, (vx, vz, dur, name) in enumerate(plan, 1):
            vx = clamp(vx, -MAX_LINEAR, MAX_LINEAR)
            vz = clamp(vz, -MAX_ANGULAR, MAX_ANGULAR)
            self.get_logger().info(
                f'[{i}/{len(plan)}] {name} x={vx:.2f} z={vz:.2f} {dur:.2f}s')
            self.run_segment(vx, vz, dur, stop_after=(i == len(plan)))
        self.get_logger().info('连续动作执行完毕，已停车')


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def main():
    parser = argparse.ArgumentParser(add_help=True, description='小车运动控制')
    parser.add_argument('action', nargs='?', default='seq',
                        help='seq|forward|back|left|right|stop')
    parser.add_argument('duration', nargs='?', type=float, default=2.0,
                        help='持续时间（秒），默认 2.0')
    parser.add_argument('--speed', type=float, default=None,
                        help='覆盖线速度 m/s（默认 %.2f）' % DEFAULT_SPEED)
    parser.add_argument('--turn', type=float, default=None,
                        help='覆盖角速度 rad/s（默认 %.2f）' % DEFAULT_TURN)
    parser.add_argument('--steps', default=None,
                        help='连续动作，如 "forward 2, back 1.5, left 1"（中间不停车）')
    args = parser.parse_args()

    action = args.action.lower()
    spd = clamp(args.speed if args.speed is not None else DEFAULT_SPEED, 0.0, MAX_LINEAR)
    trn = clamp(args.turn if args.turn is not None else DEFAULT_TURN, 0.0, MAX_ANGULAR)

    rclpy.init()
    node = Mover()

    try:
        if args.steps:
            node.run_steps(args.steps)
            return

        if action == 'stop':
            node.full_stop(seconds=1.0)
            node.get_logger().warn('停车完成（cmd_vel 归零 + 四轮电机置零）')
            return

        if action == 'seq':
            node.get_logger().info(f'执行 MOVES 序列，共 {len(MOVES)} 段')
            for i, (vx, vz, dur) in enumerate(MOVES, 1):
                vx = clamp(vx, -MAX_LINEAR, MAX_LINEAR)
                vz = clamp(vz, -MAX_ANGULAR, MAX_ANGULAR)
                node.get_logger().info(
                    f'[{i}/{len(MOVES)}] x={vx:.2f} z={vz:.2f} {dur:.2f}s')
                node.run_segment(vx, vz, dur)
                time.sleep(0.2)
            node.get_logger().info('序列执行完毕')
            return

        # 单动作
        table = {
            'forward': (spd, 0.0),
            'back':    (-spd, 0.0),
            'left':    (0.0, trn),
            'right':   (0.0, -trn),
        }
        if action not in table:
            node.get_logger().error(
                '未知动作 %s，可用: seq forward back left right stop' % action)
            return

        vx, vz = table[action]
        node.get_logger().info(f'{action}: x={vx:.2f} z={vz:.2f} {args.duration:.2f}s')
        node.run_segment(vx, vz, args.duration, label=action)
        node.get_logger().info('动作完成，已停车')

    except KeyboardInterrupt:
        node.get_logger().warn('收到 Ctrl+C，立即停车')
    finally:
        try:
            node.full_stop(seconds=2.0)   # 无论如何最后完整停车（含电机置零）
            node.get_logger().warn('FINAL STOP 已完成（电机已置零）')
        except Exception as e:        # noqa: BLE001
            print('停车补发异常：', e)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
