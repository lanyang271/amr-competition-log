#!/usr/bin/env python3
"""
小车运动脚本 —— 自己编辑动作序列即可控制前进/后退/转向/停止

运行（必须 root，DDS 隔离）：
  sudo -E env "PATH=$PATH" "PYTHONPATH=$PYTHONPATH" \
    AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH \
    LD_LIBRARY_PATH=/usr/local/lib/studica_drivers:/usr/local/lib/vmxpi:/opt/ros/humble/lib:$LD_LIBRARY_PATH \
    python3 /home/pi/motion.py

紧急停止（车一直走时）：
  sudo -E ... python3 /home/pi/motion.py stop
"""

import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# ===================== 在这里编辑动作 =====================
# 每项 = (前进速度 m/s, 转向角速度 rad/s, 持续时间 秒)
#   前进: x 为正    后退: x 为负
#   左转: z 为正    右转: z 为负
#   停止: x=0, z=0
MOVES = [
    (0.15, 0.0, 2.0),    # 前进 0.15m/s，2 秒
    (0.0, 0.0, 1.0),     # 停 1 秒
    (0.0, 0.30, 1.5),    # 左转，1.5 秒
    (0.0, 0.0, 1.0),     # 停
    (0.0, -0.30, 1.5),   # 右转，1.5 秒
    (0.0, 0.0, 1.0),     # 停
    (-0.15, 0.0, 2.0),   # 后退，2 秒
    (0.0, 0.0, 0.5),     # 停
]
# ==========================================================

RATE = 20.0  # 指令发布频率 Hz（持续发，避免锁存旧速度）


class Mover(Node):
    def __init__(self):
        super().__init__('motion_script')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def send(self, vx, vz):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(vz)
        self.pub.publish(t)

    def stop(self):
        # 连发多次零速，确保被收到
        for _ in range(5):
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    node = Mover()

    # stop 参数：只发停止，立即退出（紧急停车用）
    if len(sys.argv) > 1 and sys.argv[1] == 'stop':
        node.stop()
        node.get_logger().warn('STOP sent (only stop mode)')
        node.destroy_node()
        rclpy.shutdown()
        return

    period = 1.0 / RATE
    try:
        for i, (vx, vz, dur) in enumerate(MOVES):
            node.get_logger().info(
                f'Move {i+1}/{len(MOVES)}: x={vx}, z={vz}, {dur}s')
            steps = int(dur * RATE)
            for _ in range(steps):
                node.send(vx, vz)
                rclpy.spin_once(node, timeout_sec=period)
            node.stop()          # 每个动作结束都停一下
            time.sleep(0.3)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted')
    finally:
        node.stop()              # 无论如何最后都停
        node.get_logger().warn('FINAL STOP sent')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
