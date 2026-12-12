#!/usr/bin/env python3
"""WheelDuck サイクル試行中の関節指令と実測を記録する受動レコーダ。

静定判定未達の切り分け用。ドライバやシーンには一切干渉せず、
/joint_commands と /joint_states を購読して CSV に残すだけの観測者。
出力 CSV は analyze_wheelduck_settling.py が読む形式（列定義はそちらが正）。

使い方:
    python3 record_wheelduck_joints.py --out joints_attempt1.csv [--duration 600]

試行ドライバと同じコンテナ内で、ドライバの実行に並走させる。
時刻は /clock（sim 時刻）を優先し、未受信の間はメッセージのヘッダ stamp を使う。
"""
import argparse
import csv
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from analyze_wheelduck_settling import JOINTS, csv_header  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402


class JointRecorder(Node):
    def __init__(self, out_path):
        super().__init__('wheelduck_joint_recorder')
        self._fh = open(out_path, 'w', newline='')
        self._writer = csv.writer(self._fh)
        self._writer.writerow(csv_header())
        self._cmd = {}
        self._clock = None
        self.rows = 0
        self.create_subscription(JointState, '/joint_commands', self._on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self._on_state, 10)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)

    def _on_cmd(self, msg):
        for n, p in zip(msg.name, msg.position):
            self._cmd[n] = float(p)

    def _on_clock(self, msg):
        self._clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_state(self, msg):
        state = {n: float(p) for n, p in zip(msg.name, msg.position)}
        if not all(j in state for j in JOINTS):
            return
        if self._clock is not None:
            t = self._clock
        else:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        cmd = [self._cmd.get(j, state[j]) for j in JOINTS]
        self._writer.writerow(
            [f'{t:.4f}'] + [f'{v:.6f}' for v in cmd]
            + [f'{state[j]:.6f}' for j in JOINTS])
        self._fh.flush()
        self.rows += 1

    def close(self):
        self._fh.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', required=True, help='出力 CSV のパス')
    ap.add_argument('--duration', type=float, default=0.0,
                    help='記録秒数（実時間）。0 は終了指示まで')
    args = ap.parse_args(argv)
    rclpy.init()
    node = JointRecorder(args.out)
    try:
        if args.duration > 0:
            end = time.monotonic() + args.duration
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'[joint_recorder] rows={node.rows} out={args.out}', flush=True)
        node.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
