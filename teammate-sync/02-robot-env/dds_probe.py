#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DDS 跨用户互通测试：talker / listener"""
import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'talk'
    tag = sys.argv[2] if len(sys.argv) > 2 else 'X'
    rclpy.init()
    node = rclpy.create_node(f'dds_test_{mode}_{tag}')

    if mode == 'talk':
        pub = node.create_publisher(String, '/dds_probe', 10)
        msg = String()
        msg.data = f'hello-from-{tag}'
        for i in range(120):
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f'[talker {tag}] 已发送 120 条')
    else:
        got = []
        node.create_subscription(String, '/dds_probe', lambda m: got.append(m.data), 10)
        import time
        end = time.monotonic() + 8.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f'[listener {tag}] 收到 {len(got)} 条 | 样例: {got[:2]}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
