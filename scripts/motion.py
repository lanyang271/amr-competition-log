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
  本脚本速度会被限制在上限内，并且每一步结束、异常退出时都补发零速。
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

    def run_segment(self, vx, vz, dur, label=''):
        """持续发布 (vx, vz) 共 dur 秒，用单调时钟计时保证时长准确"""
        period = 1.0 / RATE
        start = time.monotonic()
        while time.monotonic() - start < dur:
            self.send(vx, vz)
            rclpy.spin_once(node=self, timeout_sec=period)
        self.hold_zero()
        if label:
            self.get_logger().info(f'{label} 完成 ({dur:.2f}s)，已持续发零速 {ZERO_HOLD}s')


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
    args = parser.parse_args()

    action = args.action.lower()
    spd = clamp(args.speed if args.speed is not None else DEFAULT_SPEED, 0.0, MAX_LINEAR)
    trn = clamp(args.turn if args.turn is not None else DEFAULT_TURN, 0.0, MAX_ANGULAR)

    rclpy.init()
    node = Mover()

    try:
        if action == 'stop':
            node.hold_zero(seconds=2.0)
            node.get_logger().warn('已持续发送停车指令 2 秒')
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
            node.hold_zero(seconds=2.0)   # 无论如何最后持续补发零速
            node.get_logger().warn('FINAL STOP 已持续发送 2 秒')
        except Exception as e:        # noqa: BLE001
            print('停车补发异常：', e)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
