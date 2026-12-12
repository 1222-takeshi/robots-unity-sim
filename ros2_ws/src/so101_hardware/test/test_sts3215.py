"""STS3215Bus を、決まった応答を返すだけの transport で試す（レジスタを再現する mock は別の PR）。"""
import os
import subprocess
import sys

import pytest

from so101_hardware import protocol as P
from so101_hardware.bus import ServoBus, ServoReading
from so101_hardware.sts3215 import STS3215Bus


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class ScriptedTransport:
    """送られたパケットを記録し、reply(packet) が返したバイト列を次の read で返す。read は待った分だけ時計を進める。"""

    def __init__(self, clock, reply=lambda packet: b''):
        self.clock, self.reply = clock, reply
        self.sent, self.rx, self.closed = [], b'', False

    def write(self, data):
        self.sent.append(bytes(data))
        self.rx += self.reply(bytes(data))

    def read(self, n, timeout):
        out, self.rx = self.rx[:n], self.rx[n:]
        if len(out) < n:
            self.clock.t += timeout
        return out

    def reset_input_buffer(self):
        self.rx = b''

    def close(self):
        self.closed = True


def make_bus(reply=lambda packet: b'', **kw):
    clock = Clock()
    transport = ScriptedTransport(clock, reply)
    return STS3215Bus(transport, clock=clock, **kw), transport


def state_reply(pos=2048, speed=0, load=0, err=0):
    return P.build_packet(
        1, err,
        P.u16(pos) + P.u16(P.encode_signed(speed))
        + P.u16(P.encode_signed(load, bit=10)))


def test_is_a_servo_bus():
    assert issubclass(STS3215Bus, ServoBus)


def test_ping_true_only_for_the_asked_id():
    bus, _ = make_bus(lambda p: P.build_packet(2, 0))
    assert bus.ping(2) is True
    assert bus.ping(3) is False   # 別の ID の応答しか来ない
    assert make_bus()[0].ping(1) is False   # 無応答


def test_read_states_decodes_position_speed_load_and_error_byte():
    bus, t = make_bus(lambda p: state_reply(
        pos=0x0234, speed=-300, load=-50,
        err=P.ERR_OVERHEAT | P.ERR_OVERLOAD))
    reading = bus.read_states([1])[1]
    assert reading == ServoReading(
        position=0x234, speed=-300, load=-50,
        error=P.ERR_OVERHEAT | P.ERR_OVERLOAD)
    assert P.error_names(reading.error) == ['overheat', 'overload']
    assert t.sent[-1].hex(' ') == 'ff ff fe 05 82 38 06 01 3b'


def test_read_states_leaves_out_silent_servos_and_keeps_the_rest():
    reply = state_reply(pos=100) + P.build_packet(3, 0, bytes(6))
    bus, _ = make_bus(lambda p: reply)
    assert sorted(bus.read_states([1, 2, 3])) == [1, 3]


def test_corrupt_packets_are_skipped_and_counted():
    bad = bytearray(state_reply())
    bad[-1] ^= 0xFF
    bus, _ = make_bus()
    assert [pkt[0] for pkt in bus._split_packets(b'\x00\x13' + bytes(bad) + state_reply())] == [1]
    assert bus.bad_packets == 1


def test_write_goals_sends_one_sync_write_with_clamped_ticks():
    bus, t = make_bus(goal_speed=0, goal_acc=0)   # パケットの形を見るため、goal は上限なし（0）を明示する
    bus.write_goals({1: 2048})
    assert t.sent[-1].hex(' ') == 'ff ff fe 0c 83 29 07 01 00 00 08 00 00 00 00 39'
    bus.write_goals({1: 99999, 2: -5})
    _, inst, params = P.parse_instruction(t.sent[-1])
    assert inst == P.INST_SYNC_WRITE and (params[0], params[1]) == (P.REG_ACC, 7)
    assert P.from_u16(params[4:6]) == 4095 and P.from_u16(params[12:14]) == 0
    n = len(t.sent)
    bus.write_goals({})
    assert len(t.sent) == n   # 空なら何も送らない


def test_goal_speed_and_acc_are_written():
    bus, t = make_bus(goal_speed=500, goal_acc=20)
    bus.write_goals({1: 2048})
    params = P.parse_instruction(t.sent[-1])[2]
    assert params[3] == 20 and P.from_u16(params[8:10]) == 500


def test_set_torque_writes_the_torque_register_for_each_id():
    bus, t = make_bus()
    bus.set_torque([1, 2], True)
    assert t.sent[-1] == P.sync_write(P.REG_TORQUE_ENABLE, 1, [(1, b'\x01'), (2, b'\x01')])
    bus.set_torque([1], False)
    assert t.sent[-1] == P.sync_write(P.REG_TORQUE_ENABLE, 1, [(1, b'\x00')])


def renaming_servo(old_id, new_id, taken=()):
    """old_id のサーボのまね。ID の書き込み後は new_id で答える。taken の ID は最初から答える（衝突のまね）。"""
    ids = {old_id, *taken}

    def reply(packet):
        sid, inst, params = P.parse_instruction(packet)
        if inst == P.INST_WRITE and params[0] == P.REG_ID and sid in ids:
            ids.discard(sid)
            ids.add(params[1])
            return P.build_packet(sid, 0)
        return P.build_packet(sid, 0) if sid in ids else b''
    return reply


def test_set_id_unlocks_writes_and_locks_and_rejects_bad_ids():
    bus, t = make_bus(renaming_servo(1, 9))
    assert bus.set_id(1, 9) is True
    writes = [p for p in t.sent if P.parse_instruction(p)[1] == P.INST_WRITE]
    assert writes == [
        P.write(1, P.REG_LOCK, b'\x00'), P.write(1, P.REG_ID, b'\x09'),
        P.write(9, P.REG_LOCK, b'\x01')]
    for bad in (0, P.MAX_ID + 1):
        with pytest.raises(ValueError):
            bus.set_id(1, bad)


def test_set_id_refuses_an_id_that_already_answers():
    bus, t = make_bus(renaming_servo(1, 9, taken=[9]))
    with pytest.raises(ValueError, match='in use'):
        bus.set_id(1, 9)
    assert all(P.parse_instruction(p)[1] == P.INST_PING for p in t.sent)   # 何も書いていない


def test_set_id_fails_without_writing_the_id_when_the_servo_does_not_answer():
    bus, t = make_bus()
    assert bus.set_id(1, 9) is False
    assert not any(
        P.parse_instruction(p)[1] == P.INST_WRITE
        and P.parse_instruction(p)[2][0] == P.REG_ID
        for p in t.sent)


def test_set_id_fails_when_the_unlock_is_answered_with_an_error():
    def reply(packet):
        sid, inst, params = P.parse_instruction(packet)
        if sid != 1:
            return b''   # 変更先の 9 は空き
        return P.build_packet(sid, P.ERR_OVERLOAD if inst == P.INST_WRITE else 0)
    bus, t = make_bus(reply)
    assert bus.set_id(1, 9) is False
    assert not any(
        P.parse_instruction(p)[1] == P.INST_WRITE
        and P.parse_instruction(p)[2][0] == P.REG_ID
        for p in t.sent)


def test_set_id_reports_a_failed_relock_instead_of_success():
    inner = renaming_servo(1, 9)

    def reply(packet):
        sid, inst, params = P.parse_instruction(packet)
        return b'' if inst == P.INST_WRITE and params == bytes([P.REG_LOCK, 1]) else inner(packet)
    bus, _ = make_bus(reply)
    with pytest.raises(OSError, match='lock'):
        bus.set_id(1, 9)


def test_a_header_byte_before_a_reply_does_not_cost_the_reply():
    bus, _ = make_bus(lambda p: b'\xff' + state_reply(pos=100))
    assert bus.read_states([1])[1].position == 100


def test_a_noise_byte_before_a_reply_does_not_cost_the_reply():
    bus, _ = make_bus(lambda p: b'\x00' + state_reply(pos=100))
    assert bus.read_states([1])[1].position == 100


def test_close_closes_the_transport():
    bus, t = make_bus()
    bus.close()
    assert t.closed


def test_pyserial_is_not_imported_by_the_bus():
    code = ("import sys; sys.path.insert(0, %r); "
            "import so101_hardware.sts3215; "
            "assert 'serial' not in sys.modules")
    here = os.path.dirname(os.path.abspath(__file__))
    subprocess.run([sys.executable, '-c', code % os.path.join(here, '..')], check=True)


# --- M-1: 現在位置の符号ビット -------------------------------------------------

def test_read_states_decodes_a_negative_position():
    bus, _ = make_bus(lambda p: state_reply(pos=0x8005))   # 符号ビット + 大きさ 5 = -5
    assert bus.read_states([1])[1].position == -5


def test_read_states_treats_an_out_of_range_position_as_abnormal():
    bus, _ = make_bus(lambda p: state_reply(pos=0x1000))   # 大きさ 4096 は 1 回転（0〜4095）の範囲外
    assert bus.read_states([1]) == {}
    assert bus.bad_packets == 1


# --- M-2: broadcast ID の拒否 --------------------------------------------------

def test_write_register_rejects_the_broadcast_id():
    bus, t = make_bus()
    with pytest.raises(ValueError):
        bus.write_register(P.BROADCAST_ID, P.REG_ID, b'\x01')
    assert t.sent == []


def test_set_id_rejects_a_broadcast_old_id_without_sending():
    bus, t = make_bus()
    with pytest.raises(ValueError):
        bus.set_id(P.BROADCAST_ID, 5)
    assert t.sent == []


def test_write_goals_rejects_ids_outside_the_single_servo_range():
    bus, t = make_bus()
    for bad in (P.BROADCAST_ID, 0, P.MAX_ID + 1):
        with pytest.raises(ValueError):
            bus.write_goals({bad: 100})
    assert t.sent == []


# --- M-3: goal_speed / goal_acc の既定値と範囲 ---------------------------------

def test_goal_defaults_are_conservative_not_servo_max():
    bus, _ = make_bus()
    assert bus.goal_speed == 1000 and bus.goal_acc == 50   # 0（サーボの最大）ではない


def test_goal_speed_and_acc_ranges_are_validated():
    for kw in ({'goal_speed': -1}, {'goal_speed': P.GOAL_SPEED_MAX + 1}, {'goal_speed': 40000},
               {'goal_acc': -1}, {'goal_acc': P.GOAL_ACC_MAX + 1}):
        with pytest.raises(ValueError):
            make_bus(**kw)
    bus, _ = make_bus(goal_speed=0, goal_acc=0)                       # 明示すれば上限なし（0）も選べる
    assert bus.goal_speed == 0 and bus.goal_acc == 0
    bus, _ = make_bus(goal_speed=P.GOAL_SPEED_MAX, goal_acc=P.GOAL_ACC_MAX)
    assert bus.goal_speed == P.GOAL_SPEED_MAX and bus.goal_acc == P.GOAL_ACC_MAX
