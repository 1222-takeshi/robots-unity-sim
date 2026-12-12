"""公開グラフを採って JSON に書き、終了する（R-01）。

  ros2 run sim2real_bringup graph_probe --ros-args -p out:=/tmp/graph.json -p settle_s:=6.0 -p sample_s:=3.0

settle_s 待ってから、トピック・型・publisher の QoS・サービスを採る。frame_id は各トピックを sample_s 購読して
最初に来たメッセージから採る（header.frame_id、/tf は parent->child、Odometry は child_frame_id も）。
自分自身（graph_probe）の購読は結果に影響しない（publisher の情報だけを使う）。
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message

SKIP = ('/rosout', '/parameter_events')


def frames_of(msg):
    out = []
    if hasattr(msg, 'transforms'):
        out += [f'{t.header.frame_id}->{t.child_frame_id}' for t in msg.transforms]
    else:
        if hasattr(msg, 'header') and msg.header.frame_id:
            out.append(msg.header.frame_id)
        if hasattr(msg, 'child_frame_id') and msg.child_frame_id:
            out.append(msg.child_frame_id)
    return out


class Probe(Node):

    def __init__(self):
        super().__init__('graph_probe')
        self.declare_parameter('out', '/tmp/graph.json')
        self.declare_parameter('settle_s', 6.0)
        self.declare_parameter('sample_s', 3.0)

    def snapshot(self):
        topics, qos = {}, {}
        for name, types in self.get_topic_names_and_types():
            if name in SKIP or not types:
                continue
            topics[name] = types[0]
            infos = self.get_publishers_info_by_topic(name)
            # history depth は DDS の discovery で伝わらず（rmw は 0 を返す）、観測できない。depth は静的検査で確かめる（it_graph.sh）
            qos[name] = sorted({f'{i.qos_profile.reliability.name}/{i.qos_profile.durability.name}'
                                for i in infos})
        services = {n: t[0] for n, t in self.get_service_names_and_types() if t}
        return topics, qos, services

    def sample_frames(self, topics, qos, seconds):
        frames, subs = {}, []
        for name, typ in topics.items():
            if not qos.get(name):
                continue   # publisher がいない（購読だけのトピック）
            try:
                cls = get_message(typ)
            except Exception:   # noqa: BLE001  型を import できないトピックは frame を採らない
                continue
            prof = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                              history=HistoryPolicy.KEEP_LAST, depth=10)
            if name in ('/tf_static',):
                prof = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                  history=HistoryPolicy.KEEP_LAST, depth=10)
            subs.append(self.create_subscription(
                cls, name, lambda m, n=name: frames.setdefault(n, set()).update(frames_of(m)), prof))
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return {n: sorted(v) for n, v in frames.items() if v}


def main(args=None):
    rclpy.init(args=args)
    node = Probe()
    try:
        end = time.monotonic() + node.get_parameter('settle_s').value
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        topics, qos, services = node.snapshot()
        frames = node.sample_frames(topics, qos, node.get_parameter('sample_s').value)
        graph = {'topics': topics, 'qos': qos, 'services': services, 'frame_ids': frames}
        with open(node.get_parameter('out').value, 'w') as f:
            json.dump(graph, f, indent=1, sort_keys=True)
        print(f'graph_probe: {len(topics)} topics, {len(services)} services -> {node.get_parameter("out").value}')
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
