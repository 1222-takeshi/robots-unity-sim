"""Unity の代わりに /sim/reset を受ける ROS ノード（試験用・Unity なしで呼び出し側を開発するとき用）。

SimResetService.cs（Unity）と同じ規則で動く: 新しい seq は実行して応答、処理中の再送は無視、完了済みの再送は同じ stamp で再応答。
パラメータ: drop_first（最初の n 件の要求を黙って捨てる。要求の消失を模擬）、delay_s（リセットにかける秒数）。
stamp は起動からの壁時計 [s]（sim 時刻の代わり）。
"""
import sys
import time
from typing import Dict, Set

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header

from sim_common_bringup.sim_reset import DONE_TOPIC, REQUEST_TOPIC, parse_seq, reliable_qos


class FakeSimReset(Node):
    def __init__(self, drop_first: int = 0, delay_s: float = 0.0, name: str = 'fake_sim_reset'):
        super().__init__(name)
        self.drop_first = drop_first
        self.delay_s = delay_s
        self.executed = 0            # 実行した要求の数（再送・再応答は数えない）
        self.replays = 0
        self.ignored = 0
        self.dropped = 0
        self.rejected = 0
        self._t0 = time.monotonic()
        self._in_flight: Set[int] = set()
        self._done: Dict[int, Header] = {}
        self._pub = self.create_publisher(Header, DONE_TOPIC, reliable_qos())
        self._sub = self.create_subscription(Header, REQUEST_TOPIC, self._on_request, reliable_qos())

    def _sim_now(self) -> Header:
        t = time.monotonic() - self._t0
        h = Header()
        h.stamp.sec = int(t)
        h.stamp.nanosec = int((t - int(t)) * 1e9)
        return h

    def _on_request(self, msg: Header) -> None:
        seq = parse_seq(msg.frame_id)
        if seq is None:
            self.rejected += 1
            return
        if self.dropped < self.drop_first:
            self.dropped += 1
            return
        if seq in self._done:
            self.replays += 1
            self._pub.publish(self._done[seq])
        elif seq in self._in_flight:
            self.ignored += 1
        else:
            self._in_flight.add(seq)
            self.executed += 1
            if self.delay_s > 0:
                timer = None

                def finish():
                    timer.cancel()
                    self.destroy_timer(timer)
                    self._finish(seq)
                timer = self.create_timer(self.delay_s, finish)
            else:
                self._finish(seq)

    def _finish(self, seq: int) -> None:
        done = self._sim_now()
        done.frame_id = str(seq)
        self._in_flight.discard(seq)
        self._done[seq] = done
        self._pub.publish(done)


def main(argv=None) -> int:
    rclpy.init(args=argv)
    node = FakeSimReset()
    node.declare_parameter('drop_first', 0)
    node.declare_parameter('delay_s', 0.0)
    node.drop_first = node.get_parameter('drop_first').value
    node.delay_s = node.get_parameter('delay_s').value
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
