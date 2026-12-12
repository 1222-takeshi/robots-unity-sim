#!/usr/bin/env python3
"""ros_topic_stats.py - 指定トピックを一定時間 subscribe して件数・平均レート・到着間隔を JSON で出す（コンテナ内で実行）

AC-F1-4（負荷試験の欠落と周期）で使う。Unity 側の load_result（送信件数）と突き合わせて欠落率を出す。
例: ros-env python3 /robots-unity-sim/tools/ros_topic_stats.py --duration 70 \
      /clock:rosgraph_msgs/msg/Clock /imu:sensor_msgs/msg/Imu /joint_states:sensor_msgs/msg/JointState
QoS は Reliable / Volatile / KeepLast(100)（Endpoint の publisher は Reliable）。
"""
import argparse
import importlib
import json
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy


def load_type(spec):
    pkg, _, name = spec.split("/")
    return getattr(importlib.import_module(pkg + ".msg"), name)


def pct(xs, q):
    if not xs:
        return None
    s = sorted(xs)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--json", default="", help="結果の保存先（例 /eval/<run_id>/ros_stats.json）")
    ap.add_argument("topics", nargs="+", help="topic:pkg/msg/Type")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("f1_topic_stats")
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
    stats = {}
    for t in a.topics:
        name, typ = t.split(":", 1)
        stats[name] = {"type": typ, "times": []}
        node.create_subscription(load_type(typ), name, lambda _m, n=name: stats[n]["times"].append(time.monotonic()), qos)
    end = time.monotonic() + a.duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    out = {"duration_s": a.duration, "topics": {}}
    for name, s in stats.items():
        ts = s["times"]
        iv = [(b - c) * 1000.0 for c, b in zip(ts, ts[1:])]
        active = (ts[-1] - ts[0]) if len(ts) > 1 else 0.0
        out["topics"][name] = {
            "type": s["type"], "count": len(ts),
            "active_s": round(active, 3),
            "rate_hz_active": round((len(ts) - 1) / active, 2) if active > 0 else None,
            "interval_ms_p50": pct(iv, 0.5), "interval_ms_p95": pct(iv, 0.95), "interval_ms_max": max(iv) if iv else None,
        }
    txt = json.dumps(out, indent=2)
    print(txt)
    if a.json:
        with open(a.json, "w") as f:
            f.write(txt)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
