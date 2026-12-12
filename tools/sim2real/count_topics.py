#!/usr/bin/env python3
"""count_topics.py <topic>... - 指定したトピックの受信数を数え、最初のメッセージから --idle 秒 来なければ JSON を出して終了する。

トピックの型は、他のプロセスが出している publisher から調べる（最初の publisher が現れるまで待つ）。
--bag を渡すと型を bag のメタデータから取り（/reference/<名前> は <名前> の型）、publisher より前に購読を作る
（publisher が現れてから購読すると、先頭の数メッセージを取りこぼす）。
--gate-replay を渡すと、開始直後に止まっている rosbag2 player の再開を、数える購読が
全て publisher とマッチするまで遅らせる（購読を作るだけでは、先頭はマッチング完了前に
出て届かないことがあるため）。player の起動側が --start-paused で止めておく前提で、
再生中の player は止めない（途中で止めて再開すると /clock が巻き戻る実測があるため）。
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message


def gate_replay(node, expect, appear_s=15.0, gate_s=3.0, extra_s=0.4):
    """止まっている player の再開を、expect の購読が全てマッチしてからにする。

    player は launch 側が起動する。it_replay.sh は shim 経由で --start-paused を
    付けるので、player は publisher を作った状態で止まっている。その間に購読との
    マッチング（DDS の発見は双方向）を済ませ、少し置いてから resume する。
    止まっている間は /clock も止まる（clock_guard の 5 s 制限）ので、待ちの合計は
    gate_s 以内に収め、使い切ったら再開して従来どおり数える。
    player が現れない・止まっていない（shim なしで再生中）場合は触らずに数える。
    """
    from rosbag2_interfaces.srv import IsPaused, Resume
    resume = node.create_client(Resume, '/rosbag2_player/resume')
    is_paused = node.create_client(IsPaused, '/rosbag2_player/is_paused')

    def call(cli, req, timeout=2.0):
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def spin_until(t_end):
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.02)

    end = time.monotonic() + appear_s
    while not is_paused.service_is_ready() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not is_paused.service_is_ready():
        print('count_topics: gate-replay: player not found; counting without the gate', file=sys.stderr)
        return
    deadline = time.monotonic() + gate_s
    paused = False
    while time.monotonic() < deadline and not paused:
        r = call(is_paused, IsPaused.Request(), timeout=0.5)
        if r is not None:
            if not r.paused:
                print('count_topics: gate-replay: player is not paused; counting without the gate', file=sys.stderr)
                return
            paused = True
    if not paused:
        print('count_topics: gate-replay: could not confirm the paused player; counting without the gate', file=sys.stderr)
        return
    while time.monotonic() < deadline:
        if all(node.count_publishers(t) > 0 for t in expect):
            break
        rclpy.spin_once(node, timeout_sec=0.02)
    spin_until(min(time.monotonic() + extra_s, deadline))
    if call(resume, Resume.Request(), timeout=1.0) is None:
        print('count_topics: gate-replay: resume did not answer', file=sys.stderr)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('topics', nargs='+')
    p.add_argument('--idle', type=float, default=3.0)
    p.add_argument('--start-timeout', type=float, default=30.0)
    p.add_argument('--out', default='')
    p.add_argument('--bag', default='')
    p.add_argument('--gate-replay', action='store_true')
    a = p.parse_args()
    rclpy.init()
    n = Node('count_topics')
    counts = {t: 0 for t in a.topics}
    subs, last = {}, [None]

    def make(t):
        def cb(_):
            counts[t] += 1
            last[0] = time.monotonic()
        return cb
    qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=5000)
    if a.bag:
        from sim2real_bringup import bag_io
        types = {k: v[0] for k, v in bag_io.bag_topics(a.bag).items()}
        for name in counts:
            typ = types.get(name) or types.get(name.removeprefix('/reference'))
            if typ:
                subs[name] = n.create_subscription(get_message(typ), name, make(name), qos)
    if a.gate_replay and a.bag:
        # publisher が付くのは、bag にある名前か、その /reference 側だけ。
        # 元の名前は remap で /reference 側へ移るので publisher は付かない。
        expect = [t for t in subs
                  if (t.removeprefix('/reference') if t.startswith('/reference') else t) in types
                  and '/reference' + t not in counts]
        if expect:
            try:
                gate_replay(n, expect)
            except Exception as e:   # gate の失敗で数え自体を止めない
                print(f'count_topics: gate-replay failed ({e}); counting without the gate', file=sys.stderr)
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.start_timeout or last[0] is not None:
        rclpy.spin_once(n, timeout_sec=0.1)
        for name, types in n.get_topic_names_and_types():
            if name in counts and name not in subs and types and n.count_publishers(name) > 0:
                subs[name] = n.create_subscription(get_message(types[0]), name, make(name), qos)
        if last[0] is not None and time.monotonic() - last[0] > a.idle:
            break
    out = json.dumps(counts)
    print(out)
    if a.out:
        open(a.out, 'w').write(out)
    rclpy.shutdown()
    return 0 if any(counts.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
