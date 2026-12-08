#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cmd_vel 超时自停安全层（watchdog）

背景：
    底盘 controller_node 内部的 twist_subscriber 是「保持最后指令」型驱动：
    收到一次 Twist 就持续驱动电机，没有任何超时保护。程序崩溃、网络断开、
    发布进程被杀，车都会带着最后一个速度一直跑。

本节点作用：
    /cmd_vel  --->  [本节点]  --->  /cmd_vel_safe ---> chassis

    1. 超过 timeout 秒没收到新的速度指令，立刻下发零速度；
    2. 对线速度/角速度做硬上限钳制，防止误发大速度；
    3. 收到 NaN / inf 直接当零处理；
    4. 启动瞬间先发零，清掉可能残留的旧指令；
    5. 收到 SIGINT/SIGTERM 时不立即关通信上下文，先连发若干帧零速再退出。

设计要点（踩过的坑）：
    rclpy 默认的信号处理会先 try_shutdown()，把上下文关掉。此时就算在
    finally 里 publish 零速也发不出去（rcl_publish 直接返回 CLIENT_INVALID）。
    所以必须在 rclpy.init() 之后立刻接管 SIGINT/SIGTERM，改成「只置标志位」，
    由主循环自己完成「发零 -> 销毁 -> 关闭」，保证零速真的上到总线上。

注意：这是软件保险，不能替代硬件急停。真机测试必须有人在场、手能碰到急停。
      kill -9 或断电时任何软件兜底都失效，所以急停必须独立于软件。
"""

import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist


class CmdVelWatchdog(Node):
    def __init__(self):
        super().__init__('cmd_vel_watchdog')

        self.declare_parameter('timeout', 0.4)          # 秒，超时即停
        self.declare_parameter('publish_rate', 20.0)    # Hz，输出频率
        self.declare_parameter('max_linear', 0.5)       # m/s，线速度硬上限
        self.declare_parameter('max_angular', 1.0)      # rad/s，角速度硬上限
        self.declare_parameter('shutdown_stop_frames', 8)   # 退出前补发零速帧数

        self.timeout = float(self.get_parameter('timeout').value)
        self.rate = float(self.get_parameter('publish_rate').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.stop_frames = int(self.get_parameter('shutdown_stop_frames').value)

        if self.rate <= 0.0:
            self.rate = 20.0
        if self.timeout <= 0.0:
            self.timeout = 0.4
        if self.stop_frames <= 0:
            self.stop_frames = 8

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.pub = self.create_publisher(Twist, '/cmd_vel_safe', qos)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd, qos)

        self.last_cmd = Twist()
        self.last_rx = None          # 收到最后一条指令的单调时钟
        self.holding = False         # 当前是否处于「超时自停」状态
        self.clamped_warned = False
        self.rx_count = 0
        self.stop_requested = False  # 收到 SIGINT/SIGTERM 后置位

        self.zero = Twist()

        period = 1.0 / self.rate
        self.timer = self.create_timer(period, self.tick)

        # 启动先清一次残留指令
        for _ in range(3):
            self.pub.publish(self.zero)
            time.sleep(0.02)

        self.get_logger().info(
            'cmd_vel 安全层已启动: /cmd_vel -> /cmd_vel_safe | '
            f'超时 {self.timeout:.2f}s 自停 | '
            f'限幅 线 {self.max_linear:.2f} m/s 角 {self.max_angular:.2f} rad/s | '
            f'退出前补发 {self.stop_frames} 帧零速'
        )

    # ---------- 工具 ----------
    @staticmethod
    def _bad(v):
        return (v != v) or math.isinf(v)  # NaN 或 inf

    def _clamp(self, msg):
        """返回限幅后的 Twist；有越界就记录一次警告。"""
        out = Twist()
        lin = msg.linear
        ang = msg.angular

        vals = (lin.x, lin.y, lin.z, ang.x, ang.y, ang.z)
        if any(self._bad(v) for v in vals):
            self.get_logger().warn('收到 NaN/inf 速度指令，按停止处理', throttle_duration_sec=2.0)
            return self.zero

        clamped = False

        def lim(v, hi):
            nonlocal clamped
            if v > hi:
                clamped = True
                return hi
            if v < -hi:
                clamped = True
                return -hi
            return v

        out.linear.x = lim(lin.x, self.max_linear)
        out.linear.y = lim(lin.y, self.max_linear)
        out.linear.z = 0.0
        out.angular.x = 0.0
        out.angular.y = 0.0
        out.angular.z = lim(ang.z, self.max_angular)

        if clamped and not self.clamped_warned:
            self.get_logger().warn(
                f'速度超限已钳制: 线 {max(abs(lin.x), abs(lin.y)):.2f} -> {self.max_linear:.2f}, '
                f'角 {abs(ang.z):.2f} -> {self.max_angular:.2f}'
            )
            self.clamped_warned = True

        return out

    # ---------- 回调 ----------
    def on_cmd(self, msg):
        self.last_rx = time.monotonic()
        self.rx_count += 1
        self.last_cmd = self._clamp(msg)
        if self.holding:
            self.holding = False
            self.get_logger().info('收到新速度指令，恢复跟随')

    def request_stop(self, signum, _frame):
        """信号处理：只置标志位，真正的发零交给主循环，避免上下文被提前关闭。"""
        self.get_logger().warn(f'收到信号 {signum}，准备停车退出')
        self.stop_requested = True

    # ---------- 主循环 ----------
    def tick(self):
        if self.stop_requested:
            return  # 交给 graceful_stop() 收尾，这里不再下发速度

        now = time.monotonic()

        # 从未收到过指令，或已超时 -> 发零
        if self.last_rx is None or (now - self.last_rx) > self.timeout:
            if not self.holding:
                if self.last_rx is not None:
                    self.get_logger().warn(
                        f'超过 {self.timeout:.2f}s 未收到 /cmd_vel，已强制归零',
                        throttle_duration_sec=1.0
                    )
                self.holding = True
            self.pub.publish(self.zero)
            return

        self.pub.publish(self.last_cmd)

    def graceful_stop(self):
        """在通信上下文仍有效时连发零速，把车真正停住。"""
        try:
            self.get_logger().warn('正在下发零速停车...')
        except Exception:
            pass
        period = 1.0 / self.rate
        for _ in range(self.stop_frames):
            try:
                self.pub.publish(self.zero)
            except Exception:
                break
            time.sleep(period)
        try:
            self.get_logger().info('零速指令已下发完毕，安全层退出')
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelWatchdog()

    # 关键：接管信号，阻止 rclpy 默认处理提前关闭上下文
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, node.request_stop)
        except (ValueError, OSError):
            pass

    try:
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # 任何异常都要保证停车
        try:
            node.get_logger().error(f'安全层异常: {exc!r}，立即停车')
        except Exception:
            pass
    finally:
        if rclpy.ok():
            node.graceful_stop()
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
