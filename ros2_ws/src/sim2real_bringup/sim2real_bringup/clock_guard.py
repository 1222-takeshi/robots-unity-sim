"""/clock の監視（R-05）。use_sim_time:=true の mode（sim・replay）だけで動かす。

  終了コード 3: /clock が来ない、または（単調時計で）5 s 進まない
  終了コード 4: /clock が逆行した（安全状態 = launch ごと止める。そのエピソードは INVALID。marker_file に書く）
  5 s 未満の停止→再開は継続。
ClockMonitor は ROS に依存しない（単体試験できる）。
"""
import json
import sys

OK, STALLED, BACKWARD = 'OK', 'STALLED', 'BACKWARD'
STALL_LIMIT_S = 5.0
EXIT = {STALLED: 3, BACKWARD: 4}


class ClockMonitor:

    def __init__(self, start_mono, stall_limit_s=STALL_LIMIT_S):
        self.start, self.limit = start_mono, stall_limit_s
        self.last_sim = None
        self.last_advance = start_mono

    def on_clock(self, sim_t, mono):
        if self.last_sim is not None and sim_t < self.last_sim:
            return BACKWARD
        if self.last_sim is None or sim_t > self.last_sim:
            self.last_advance = mono
        self.last_sim = sim_t
        return OK

    def poll(self, mono):
        if mono - self.last_advance > self.limit:
            return STALLED
        return OK


def main(args=None):
    import time

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock

    rclpy.init(args=args)
    node = Node('clock_guard', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, False)])
    node.declare_parameter('marker_file', '')
    mon = ClockMonitor(time.monotonic())
    verdict = []

    def on_clock(msg):
        sim_t = msg.clock.sec + msg.clock.nanosec * 1e-9
        prev = mon.last_sim
        r = mon.on_clock(sim_t, time.monotonic())
        if r != OK:
            verdict.append(r)
            print(f'clock_guard: /clock {prev} -> {sim_t}', file=sys.stderr)
    # bag player の /clock は BEST_EFFORT（ClockQoS）。RELIABLE で購読すると接続されず、5 s で STALLED になる。
    # BEST_EFFORT の購読はどちらの publisher とも接続できる。
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=100)
    node.create_subscription(Clock, '/clock', on_clock, qos)
    rc = 0
    try:
        while rclpy.ok() and not verdict:
            rclpy.spin_once(node, timeout_sec=0.05)
            r = mon.poll(time.monotonic())
            if r != OK:
                verdict.append(r)
    except KeyboardInterrupt:
        pass
    if verdict:
        rc = EXIT[verdict[0]]
        print(f'clock_guard: {verdict[0]} -> exit {rc}', file=sys.stderr)
        marker = node.get_parameter('marker_file').value
        if marker:
            with open(marker, 'w') as f:
                json.dump({'status': 'INVALID' if verdict[0] == BACKWARD else 'FAIL', 'reason': verdict[0]}, f)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
