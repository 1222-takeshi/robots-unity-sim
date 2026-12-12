"""/sim/reset の呼び出し側（F3a）。仕様は docs/sim_common/sim_reset.md。

トピック方式: 要求 /sim/reset_request、応答 /sim/reset_done（どちらも std_msgs/Header、reliable）。
  要求: frame_id = 10 進の seq、stamp = 呼ぶ側の時刻（参考）
  応答: frame_id = 同じ seq、stamp = リセット後の最初の物理ステップの sim 時刻
呼ぶ側は timeout_s（壁時計。use_sim_time でも /clock が止まっていても同じ）で待ち、応答がなければ同じ seq で再送する。
応答の stamp より前のデータは is_stale() で捨てる。
"""
import random
import time
from dataclasses import dataclass
from typing import Optional, Tuple, Union

import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from std_msgs.msg import Header

REQUEST_TOPIC = '/sim/reset_request'
DONE_TOPIC = '/sim/reset_done'
UINT32_MAX = 0xFFFFFFFF

StampLike = Union[Time, Tuple[int, int]]


class SimResetTimeout(RuntimeError):
    """max_attempts 回送っても応答が来なかった。"""


@dataclass(frozen=True)
class ResetResult:
    seq: int
    stamp: Time          # 応答の stamp（sim 時刻）。これより前の stamp のデータはリセット前
    attempts: int        # 要求を送った回数（1 = 再送なし）
    elapsed_s: float     # 最初の送信から応答までの壁時計 [s]


def reliable_qos(depth: int = 10) -> QoSProfile:
    """要求・応答の QoS: reliable / volatile / keep_last（depth は 1 以上）。"""
    if depth < 1:
        raise ValueError('depth must be >= 1')
    return QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                      durability=QoSDurabilityPolicy.VOLATILE,
                      history=QoSHistoryPolicy.KEEP_LAST, depth=depth)


def parse_seq(frame_id: str) -> Optional[int]:
    """frame_id を seq にする。10 進の uint32 だけ受け付け、それ以外（先頭 0・符号・空白など）は None。"""
    if not frame_id or len(frame_id) > 10 or not frame_id.isascii() or not frame_id.isdigit():
        return None
    if len(frame_id) > 1 and frame_id[0] == '0':
        return None
    v = int(frame_id)
    return v if v <= UINT32_MAX else None


def _key(stamp: StampLike) -> Tuple[int, int]:
    if isinstance(stamp, tuple):
        return stamp
    return (stamp.sec, stamp.nanosec)


class SimResetClient:
    """node に要求の publisher と応答の subscription を作る。

    reset(spin=True) は node を自分で回す（rclpy.spin_once）。node を別の executor / スレッドが回しているときは spin=False。
    """

    def __init__(self, node: Node, request_topic: str = REQUEST_TOPIC, done_topic: str = DONE_TOPIC,
                 timeout_s: float = 2.0, max_attempts: int = 5, first_seq: Optional[int] = None,
                 qos_depth: int = 10):
        if timeout_s <= 0:
            raise ValueError('timeout_s must be > 0')
        if max_attempts < 1:
            raise ValueError('max_attempts must be >= 1')
        self._node = node
        self.request_topic = request_topic
        self.done_topic = done_topic
        self.timeout_s = timeout_s
        self.max_attempts = max_attempts
        # 再起動した呼び出し側が前の実行と同じ seq から始めると、Unity が覚えている完了済みの seq と衝突して古い応答が返る。
        # 既定は乱数から始める。
        self._next_seq = first_seq if first_seq is not None else random.randint(1, 0x7FFFFFFF)
        if not 0 <= self._next_seq <= UINT32_MAX:
            raise ValueError('first_seq must be a uint32')
        self._pub = node.create_publisher(Header, request_topic, reliable_qos(qos_depth))
        self._sub = node.create_subscription(Header, done_topic, self._on_done, reliable_qos(qos_depth))
        self._waiting_seq: Optional[int] = None
        self._answer: Optional[Header] = None
        self._last_key: Optional[Tuple[int, int]] = None
        self.sent_count = 0

    @property
    def last_stamp(self) -> Optional[Time]:
        """直近に成功したリセットの応答 stamp。まだなければ None。"""
        if self._last_key is None:
            return None
        return Time(sec=self._last_key[0], nanosec=self._last_key[1])

    def is_stale(self, stamp: StampLike) -> bool:
        """リセットより前のデータか。直近の応答 stamp より前なら True（等しければ False）。リセット前なら常に False。"""
        return self._last_key is not None and _key(stamp) < self._last_key

    def wait_for_sim(self, timeout_s: float = 30.0, spin: bool = True) -> bool:
        """Unity 側の購読・発行が見える（discovery 済み）まで待つ。見えたら True。"""
        deadline = time.monotonic() + timeout_s
        while True:
            if (self._node.count_subscribers(self.request_topic) > 0
                    and self._node.count_publishers(self.done_topic) > 0):
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            self._sleep(min(0.1, remaining), spin)

    def reset(self, spin: bool = True) -> ResetResult:
        """リセットを要求して応答を待つ。timeout_s で同じ seq を再送し、max_attempts 回で SimResetTimeout。"""
        seq = self._take_seq()
        self._waiting_seq = seq
        self._answer = None
        t_start = time.monotonic()
        try:
            for attempt in range(1, self.max_attempts + 1):
                self._send(seq)
                deadline = time.monotonic() + self.timeout_s
                while self._answer is None:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    self._sleep(min(0.05, remaining), spin)
                if self._answer is not None:
                    stamp = self._answer.stamp
                    self._last_key = _key(stamp)
                    return ResetResult(seq=seq, stamp=Time(sec=stamp.sec, nanosec=stamp.nanosec),
                                       attempts=attempt, elapsed_s=time.monotonic() - t_start)
            raise SimResetTimeout(
                f'no {self.done_topic} for seq={seq} after {self.max_attempts} attempts x {self.timeout_s}s')
        finally:
            self._waiting_seq = None

    def send_raw(self, seq: int) -> None:
        """同じ seq をそのまま送る（試験用。応答は待たない）。"""
        self._send(seq)

    def _take_seq(self) -> int:
        seq = self._next_seq
        self._next_seq = seq + 1 if seq < UINT32_MAX else 1
        return seq

    def _send(self, seq: int) -> None:
        msg = Header()
        msg.stamp = self._node.get_clock().now().to_msg()
        msg.frame_id = str(seq)
        self._pub.publish(msg)
        self.sent_count += 1

    def _on_done(self, msg: Header) -> None:
        seq = parse_seq(msg.frame_id)
        if seq is None or seq != self._waiting_seq:
            return  # 前の要求の遅れた応答・再応答、または不正な frame_id
        if self._answer is None:
            self._answer = msg

    def _sleep(self, seconds: float, spin: bool) -> None:
        if spin:
            rclpy.spin_once(self._node, timeout_sec=seconds)
        else:
            time.sleep(seconds)
