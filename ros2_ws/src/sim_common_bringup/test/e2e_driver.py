#!/usr/bin/env python3
"""実機の Unity（SimResetE2ETests）に対する /sim/reset の E2E 駆動（pytest ではない。コンテナ内で python3 e2e_driver.py）。

Unity は SIMRESET_DELAYS="0,2.5,0" で起動している前提（リセットの実行 1 回目 0 s、2 回目 2.5 s、3 回目 0 s）。
  S1 成功             : reset() が 1 回の送信で返る（seq 一致、stamp > 0）
  S2 タイムアウト再送 : 2 回目は Unity が 2.5 s かかるので、2.0 s で同じ seq を再送し、attempts>=2 で成功する
  S3 同じ seq を 2 回 : 3 回目の reset の seq をさらに 2 回送り、同じ seq・同じ stamp の応答が 2 回返る
  S4 不正な frame_id  : "abc" を送っても応答は来ない（Unity の rejected が 1 になる）
終了時に --done-file を作る（Unity が終了する）。結果は --out に JSON で書く。判定は docs/sim_common/sim_reset.md の基準どおり。
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header

from sim_common_bringup.sim_reset import DONE_TOPIC, REQUEST_TOPIC, SimResetClient, reliable_qos


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--done-file', required=True)
    ap.add_argument('--wait', type=float, default=180.0)
    ap.add_argument('--timeout', type=float, default=2.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node('sim_reset_e2e_driver')
    raw = []
    node.create_subscription(Header, DONE_TOPIC, lambda m: raw.append((m.frame_id, m.stamp.sec, m.stamp.nanosec, time.monotonic())),
                             reliable_qos())
    client = SimResetClient(node, timeout_s=args.timeout, max_attempts=5)
    res = {'steps': {}}
    try:
        res['sim_found'] = client.wait_for_sim(args.wait)
        if not res['sim_found']:
            return 3

        r1 = client.reset()
        res['steps']['S1'] = {'seq': r1.seq, 'attempts': r1.attempts, 'stamp': [r1.stamp.sec, r1.stamp.nanosec],
                              'elapsed_s': round(r1.elapsed_s, 3)}

        r2 = client.reset()
        res['steps']['S2'] = {'seq': r2.seq, 'attempts': r2.attempts, 'stamp': [r2.stamp.sec, r2.stamp.nanosec],
                              'elapsed_s': round(r2.elapsed_s, 3)}

        r3 = client.reset()
        spin_for(node, 0.5)
        n0 = len(raw)
        client.send_raw(r3.seq)
        client.send_raw(r3.seq)
        spin_for(node, 2.0)
        replies = [x for x in raw[n0:] if x[0] == str(r3.seq)]
        res['steps']['S3'] = {'seq': r3.seq, 'first_stamp': [r3.stamp.sec, r3.stamp.nanosec],
                              'replies': [[x[1], x[2]] for x in replies]}

        n1 = len(raw)
        bad = Header()
        bad.frame_id = 'abc'
        pub = node.create_publisher(Header, REQUEST_TOPIC, reliable_qos())
        time.sleep(0.3)
        pub.publish(bad)
        spin_for(node, 1.5)
        res['steps']['S4'] = {'responses_after_bad_request': len(raw) - n1}
        return 0
    finally:
        with open(args.out, 'w') as f:
            json.dump(res, f, indent=2)
        with open(args.done_file, 'w') as f:
            f.write('done\n')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
