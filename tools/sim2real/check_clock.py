#!/usr/bin/env python3
"""check_clock.py - R-05 の時刻源の確認。

  --expect sim    /clock を購読し、/joint_states の stamp が /clock 由来の値と一致するか数える（既定 100 サンプル。
                  最初に受けた /clock より前の stamp は照合できないので数えない）。
                  /clock が単調であることも見る。
  --expect wall   /clock が来ていても（別プロセスが注入）、/joint_states の stamp は壁時計の近く（±2 s）であること。
終了コード 0: 合格、1: 不合格。
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--expect', choices=['sim', 'wall'], required=True)
    p.add_argument('--samples', type=int, default=100)
    p.add_argument('--timeout', type=float, default=40.0)
    a = p.parse_args()
    rclpy.init()
    node = Node('check_clock', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, False)])
    clocks, states, backward = set(), [], []
    last = [None]

    def on_clock(m):
        ns = m.clock.sec * 10**9 + m.clock.nanosec
        if last[0] is not None and ns < last[0]:
            backward.append(ns)
        last[0] = ns
        clocks.add(ns)

    def on_state(m):
        states.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, time.time_ns()))
    node.create_subscription(Clock, '/clock', on_clock, 1000)
    node.create_subscription(JointState, '/joint_states', on_state, 100)
    end = time.monotonic() + a.timeout
    while time.monotonic() < end and len(states) < a.samples:
        rclpy.spin_once(node, timeout_sec=0.1)
    ok = len(states) >= a.samples
    if a.expect == 'sim':
        # 購読を始める前に出た /clock 由来のスタンプ（最初に受けた /clock より前）は照合できないので数えない
        first = min(clocks) if clocks else 0
        bad = sum(1 for s, _ in states[:a.samples] if s >= first and s not in clocks)
        print(f'sim: samples={len(states)} stamps_not_from_clock={bad} clock_msgs={len(clocks)} backward={len(backward)}')
        ok = ok and bad == 0 and not backward and len(clocks) > 100
    else:
        bad = sum(1 for s, now in states[:a.samples] if abs(s - now) > 2 * 10**9)
        print(f'wall: samples={len(states)} stamps_far_from_wall={bad} clock_msgs_seen={len(clocks)}')
        ok = ok and bad == 0
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
