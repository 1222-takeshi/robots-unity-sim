#!/usr/bin/env python3
"""inject_clock.py - 既知の /clock 列（0〜10 s、100 Hz）を注入する（R-05 の mock の確認用）。"""
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


def main():
    rclpy.init()
    n = Node('inject_clock')
    pub = n.create_publisher(Clock, '/clock', 10)
    t0 = time.monotonic()
    k = 0
    while k <= 1000 and rclpy.ok():
        if time.monotonic() - t0 >= k * 0.01:
            m = Clock()
            m.clock.sec, m.clock.nanosec = divmod(k * 10_000_000, 10**9)
            pub.publish(m)
            k += 1
        time.sleep(0.001)
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
