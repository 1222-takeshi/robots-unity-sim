#!/usr/bin/env python3
"""run_scenario_s01.py - 走行シナリオ S01（直進）を実行して /odom の変位を記録する。

S01 は diff-drive-robot の docs/driving-scenarios.md の定義（初期姿勢から 1.0 m 前進、
速度の目安 0.15〜0.20 m/s）。定量基準は固定されていないため合否は判定せず、計測値だけを残す。
ddr_bringup の sim.launch.py とシミュレータが動いている状態で使う。

使い方:
    run_scenario_s01.py [--speed 0.15] [--distance 1.0] [--duration 0] [--out <json_path>] [--odom-timeout 60]

    --duration      前進指令を流す時間 [s]（シミュ時刻）。0 なら distance / speed
    --odom-timeout  /odom、/clock、/cmd_vel の購読者がそろうまで待つ時間 [s]（壁時計）

終了コード 0: 計測できた、1: /odom が来ないなどで計測できなかった。
"""
import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

PUBLISH_PERIOD_S = 0.05   # 20 Hz
STOP_S = 1.0
SETTLE_S = 1.0
STALL_TIMEOUT_S = 10.0    # /clock が進まないときに打ち切る（壁時計）


class ScenarioError(Exception):
    pass


class S01Runner(Node):
    def __init__(self):
        super().__init__('run_scenario_s01',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pose = None
        self.odom_count = 0
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = {'x': p.x, 'y': p.y, 'yaw': yaw}
        self.odom_count += 1

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def send(self, speed):
        msg = Twist()
        msg.linear.x = speed
        self.cmd_pub.publish(msg)

    def wait_ready(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose is not None and self.now_s() > 0 and self.cmd_pub.get_subscription_count() > 0:
                return
        raise ScenarioError(f'{timeout} 秒以内にそろいません（odom={self.odom_count} '
                            f'clock={self.now_s():.3f} cmd_vel_subscribers={self.cmd_pub.get_subscription_count()}）')

    def run_for(self, duration, speed=None):
        """ノードの時計で duration 秒進める。speed を渡すと、その間 20 Hz で指令を流す。"""
        start = last = next_publish = self.now_s()
        progressed = time.monotonic()
        while True:
            now = self.now_s()
            if now < last:
                raise ScenarioError('/clock が巻き戻りました')
            if now > last:
                last, progressed = now, time.monotonic()
            elif time.monotonic() - progressed > STALL_TIMEOUT_S:
                raise ScenarioError(f'/clock が {STALL_TIMEOUT_S} 秒進みません')
            if now - start >= duration:
                return
            if speed is not None and now >= next_publish:
                self.send(speed)
                next_publish = max(next_publish + PUBLISH_PERIOD_S, now)
            rclpy.spin_once(self, timeout_sec=0.005)


def measure(start, end, distance):
    """開始姿勢のフレーム（x=前方、y=左）での変位を計算する。"""
    dx, dy = end['x'] - start['x'], end['y'] - start['y']
    c, s = math.cos(start['yaw']), math.sin(start['yaw'])
    traveled = c * dx + s * dy
    dyaw = math.atan2(math.sin(end['yaw'] - start['yaw']), math.cos(end['yaw'] - start['yaw']))
    return {
        'start': start,
        'end': end,
        'traveled_m': traveled,
        'lateral_m': -s * dx + c * dy,
        'yaw_deg': math.degrees(dyaw),
        'distance_error_m': traveled - distance,
    }


def run(node, speed, distance, duration, timeout):
    node.wait_ready(timeout)
    start = dict(node.pose)
    try:
        node.run_for(duration, speed)
        node.run_for(STOP_S, 0.0)
    finally:
        # 途中で打ち切る場合も、停止指令を出してから抜ける
        if rclpy.ok():
            node.send(0.0)
    count = node.odom_count
    node.run_for(SETTLE_S)
    if node.odom_count == count:
        raise ScenarioError('停止後に /odom が来ません')
    return measure(start, dict(node.pose), distance)


def main():
    p = argparse.ArgumentParser(description='走行シナリオ S01（直進）を実行する')
    p.add_argument('--speed', type=float, default=0.15, help='前進速度 [m/s]')
    p.add_argument('--distance', type=float, default=1.0, help='目標距離 [m]')
    p.add_argument('--duration', type=float, default=0.0, help='指令時間 [s]。0 なら distance / speed')
    p.add_argument('--out', default='', help='結果 JSON の出力先')
    p.add_argument('--odom-timeout', type=float, default=60.0, help='開始前の待ち時間 [s]')
    a = p.parse_args()
    if not (math.isfinite(a.speed) and a.speed > 0 and math.isfinite(a.distance) and a.distance > 0):
        p.error('--speed と --distance は正にしてください')
    if not (math.isfinite(a.duration) and a.duration >= 0):
        p.error('--duration は 0 以上にしてください')
    duration = a.duration or a.distance / a.speed

    rclpy.init()
    node = S01Runner()
    try:
        result = run(node, a.speed, a.distance, duration, a.odom_timeout)
        if a.out:
            with open(a.out, 'w', encoding='utf-8') as f:
                f.write(json.dumps(result, indent=2) + '\n')
        print(f"S01: traveled={result['traveled_m']:.4f} m lateral={result['lateral_m']:.4f} m "
              f"yaw={result['yaw_deg']:.2f} deg distance_error={result['distance_error_m']:.4f} m "
              f"(speed={a.speed} duration={duration:.2f} s)")
    except (ScenarioError, OSError) as e:
        print(f'run_scenario_s01: {e}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
