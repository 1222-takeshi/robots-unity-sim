"""SimResetClient の試験（rclpy が要る。Humble / Jazzy のコンテナで pytest）。
相手は sim_common_bringup.fake_sim_reset.FakeSimReset（Unity と同じ規則）。合否基準は docs/sim_common/sim_reset.md「試験」。
"""
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Header

from sim_common_bringup.fake_sim_reset import FakeSimReset
from sim_common_bringup.sim_reset import (DONE_TOPIC, REQUEST_TOPIC, SimResetClient, SimResetTimeout,
                                          parse_seq, reliable_qos)


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Responder:
    """FakeSimReset を別スレッドで回す。"""

    def __init__(self, **kw):
        self.node = FakeSimReset(**kw)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def close(self):
        self.ex.shutdown()
        self.th.join(2)
        self.node.destroy_node()


def test_parse_seq():
    assert parse_seq('0') == 0
    assert parse_seq('4294967295') == 4294967295
    for bad in ['', '01', '-1', '+1', ' 1', '1.0', 'abc', '4294967296', '99999999999', '١٢']:
        assert parse_seq(bad) is None


def test_qos_depth_must_be_positive():
    with pytest.raises(ValueError):
        reliable_qos(0)
    assert reliable_qos(1).depth == 1


def test_success_single_attempt():
    resp = Responder()
    node = Node('t_success')
    try:
        c = SimResetClient(node, timeout_s=2.0, first_seq=100)
        assert c.wait_for_sim(10.0)
        r = c.reset()
        assert r.seq == 100 and r.attempts == 1
        assert resp.node.executed == 1
        assert c.last_stamp == r.stamp
        assert c.sent_count == 1
    finally:
        node.destroy_node()
        resp.close()


def test_timeout_then_resend_same_seq():
    # 最初の要求が消える -> timeout_s 後に同じ seq を再送 -> 成功。実行は 1 回
    resp = Responder(drop_first=1)
    node = Node('t_resend')
    try:
        c = SimResetClient(node, timeout_s=0.5, first_seq=200)
        assert c.wait_for_sim(10.0)
        r = c.reset()
        assert r.seq == 200 and r.attempts == 2
        assert 0.5 <= r.elapsed_s < 1.5
        assert resp.node.dropped == 1 and resp.node.executed == 1
    finally:
        node.destroy_node()
        resp.close()


def test_slow_reset_resend_is_ignored_while_in_progress():
    # リセットが timeout_s より長い -> 再送は処理中として無視され、実行は 1 回のまま応答が届く
    resp = Responder(delay_s=0.8)
    node = Node('t_slow')
    try:
        c = SimResetClient(node, timeout_s=0.3, first_seq=300)
        assert c.wait_for_sim(10.0)
        r = c.reset()
        assert r.seq == 300 and r.attempts >= 2
        assert resp.node.executed == 1 and resp.node.ignored >= 1
    finally:
        node.destroy_node()
        resp.close()


def test_no_response_raises_timeout_after_max_attempts():
    node = Node('t_noresp')
    try:
        c = SimResetClient(node, timeout_s=0.2, max_attempts=3, first_seq=1)
        t0 = time.monotonic()
        with pytest.raises(SimResetTimeout):
            c.reset()
        assert 0.55 <= time.monotonic() - t0 < 1.5
        assert c.sent_count == 3
        assert c.last_stamp is None
    finally:
        node.destroy_node()


def test_same_seq_twice_replays_same_stamp_without_reexecuting():
    resp = Responder()
    node = Node('t_dup')
    got = []
    sub = node.create_subscription(Header, DONE_TOPIC, got.append, reliable_qos())
    try:
        c = SimResetClient(node, timeout_s=2.0, first_seq=400)
        assert c.wait_for_sim(10.0)
        r = c.reset()
        for _ in range(2):
            c.send_raw(r.seq)
        deadline = time.monotonic() + 2.0
        while len(got) < 3 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(got) == 3
        assert {m.frame_id for m in got} == {'400'}
        assert len({(m.stamp.sec, m.stamp.nanosec) for m in got}) == 1
        assert resp.node.executed == 1 and resp.node.replays == 2
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        resp.close()


def test_late_answer_of_previous_seq_is_ignored():
    resp = Responder()
    node = Node('t_late')
    try:
        c = SimResetClient(node, timeout_s=2.0, first_seq=500)
        assert c.wait_for_sim(10.0)
        r1 = c.reset()
        c.send_raw(r1.seq)            # 前の seq の再応答が次の reset 中に届く
        r2 = c.reset()
        assert r2.seq == 501 and r2.attempts == 1
        assert (r2.stamp.sec, r2.stamp.nanosec) >= (r1.stamp.sec, r1.stamp.nanosec)
    finally:
        node.destroy_node()
        resp.close()


def test_stale_filter():
    node = Node('t_stale')
    try:
        c = SimResetClient(node, first_seq=1)
        assert not c.is_stale((0, 0))             # リセット前は何も捨てない
        c._last_key = (10, 500)
        assert c.is_stale((10, 499))
        assert c.is_stale((9, 999999999))
        assert not c.is_stale((10, 500))          # 等しいものは捨てない
        assert not c.is_stale((10, 501))
    finally:
        node.destroy_node()


def test_seq_rollover_skips_to_one():
    node = Node('t_roll')
    try:
        c = SimResetClient(node, first_seq=0xFFFFFFFF)
        assert c._take_seq() == 0xFFFFFFFF
        assert c._take_seq() == 1
    finally:
        node.destroy_node()


def test_use_sim_time_without_clock_does_not_hang_and_timeouts_are_wall_clock():
    # use_sim_time:=true で /clock がない -> node の時計は 0 のまま。reset の timeout は壁時計なので止まらない
    node = Node('t_simtime', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    resp = None
    try:
        c = SimResetClient(node, timeout_s=0.3, max_attempts=2, first_seq=600)
        t0 = time.monotonic()
        with pytest.raises(SimResetTimeout):
            c.reset()
        assert 0.55 <= time.monotonic() - t0 < 1.5
        assert node.get_clock().now().nanoseconds == 0
        resp = Responder()
        assert c.wait_for_sim(10.0)
        r = c.reset()                              # 相手がいれば /clock がなくても成功する
        assert r.attempts == 1
    finally:
        node.destroy_node()
        if resp:
            resp.close()


def test_use_sim_time_request_stamp_follows_clock():
    node = Node('t_simtime2', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    clk_node = Node('t_clockpub')
    got = []
    spy = clk_node.create_subscription(Header, REQUEST_TOPIC, got.append, reliable_qos())
    clk_pub = clk_node.create_publisher(Clock, '/clock', 10)
    try:
        c = SimResetClient(node, timeout_s=0.2, max_attempts=1, first_seq=700)
        msg = Clock()
        msg.clock.sec = 1234
        msg.clock.nanosec = 5
        deadline = time.monotonic() + 3.0
        while node.get_clock().now().nanoseconds == 0 and time.monotonic() < deadline:
            clk_pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            rclpy.spin_once(clk_node, timeout_sec=0.05)
        assert node.get_clock().now().nanoseconds == 1234 * 10**9 + 5
        with pytest.raises(SimResetTimeout):
            c.reset()
        deadline = time.monotonic() + 2.0
        while not got and time.monotonic() < deadline:
            rclpy.spin_once(clk_node, timeout_sec=0.05)
        assert got and got[0].stamp.sec == 1234 and got[0].frame_id == '700'
    finally:
        node.destroy_node()
        clk_node.destroy_node()
