"""本物のプロトコルの符号化・復号（STS3215Bus）を、mock の transport を通して試す。"""
import os
import subprocess
import sys

import pytest

from so101_hardware import protocol
from so101_hardware.bus import ServoReading
from helpers import FakeClock, make_bus

IDS = [1, 2, 3, 4, 5, 6]


def test_ping_all_and_missing():
    bus, mock, _ = make_bus(missing_ids=[4])
    assert [bus.ping(i) for i in IDS] == [True, True, True, False, True, True]
    assert bus.ping(9) is False   # バスにいない ID


def test_sync_read_returns_positions_for_all_servos():
    bus, _, _ = make_bus(start_ticks={1: 100, 2: 200, 3: 300, 4: 400, 5: 500, 6: 4095})
    states = bus.read_states(IDS)
    assert {i: s.position for i, s in states.items()} == {
        1: 100, 2: 200, 3: 300, 4: 400, 5: 500, 6: 4095}
    assert all(isinstance(s, ServoReading) and s.speed == 0 for s in states.values())


def test_read_states_skips_silent_servo():
    bus, _, _ = make_bus(missing_ids=[3])
    assert sorted(bus.read_states(IDS)) == [1, 2, 4, 5, 6]


def test_sync_write_goal_is_stored_in_the_register_bytes():
    bus, mock, _ = make_bus()
    bus.write_goals({1: 1000, 2: 3000})
    assert mock.goal_ticks(1) == 1000 and mock.goal_ticks(2) == 3000 and mock.goal_ticks(3) == 2048
    sent = mock.sent[-1]
    # 実際に Sync Write のパケットが出ている
    assert sent[2] == protocol.BROADCAST_ID and sent[4] == protocol.INST_SYNC_WRITE


def test_goal_is_clamped_to_ticks_range():
    bus, mock, _ = make_bus()
    bus.write_goals({1: 99999, 2: -5})
    assert mock.goal_ticks(1) == 4095 and mock.goal_ticks(2) == 0


def test_torque_on_off():
    bus, mock, _ = make_bus()
    assert mock.torque(1) == 0
    bus.set_torque([1, 2], True)
    assert (mock.torque(1), mock.torque(2), mock.torque(3)) == (1, 1, 0)
    bus.set_torque([1], False)
    assert mock.torque(1) == 0


def test_servo_moves_only_with_torque_and_follows_first_order():
    bus, mock, clock = make_bus(tau_s=0.1, max_speed_ticks_s=1e6)
    bus.write_goals({1: 3000})
    clock.advance(1.0)
    assert bus.read_states([1])[1].position == 2048   # トルクなし: 動かない
    bus.set_torque([1], True)
    clock.advance(0.1)
    p = bus.read_states([1])[1].position
    assert 2048 + 0.55 * 952 < p < 2048 + 0.75 * 952   # 約 1 - e^-1 = 63%
    clock.advance(1.5)
    assert abs(bus.read_states([1])[1].position - 3000) <= 1


def test_speed_limit_bounds_motion():
    bus, mock, clock = make_bus(tau_s=0.01, max_speed_ticks_s=1000.0)
    bus.set_torque([1], True)
    bus.write_goals({1: 4000})
    clock.advance(0.5)
    r = bus.read_states([1])[1]
    assert r.position == pytest.approx(2048 + 500, abs=3) and r.speed == pytest.approx(1000, abs=1)


def test_negative_speed_is_decoded_with_sign():
    bus, _, clock = make_bus(tau_s=0.01, max_speed_ticks_s=1000.0)
    bus.set_torque([1], True)
    bus.write_goals({1: 100})
    clock.advance(0.2)
    assert bus.read_states([1])[1].speed == pytest.approx(-1000, abs=1)


def test_latency_delays_the_reply():
    clock = FakeClock()
    bus, mock, _ = make_bus(clock=clock, latency_s=0.01)
    bus.timeout_s = 0.005
    assert bus.ping(1) is False       # 待ち時間より短いと取れない
    bus.timeout_s = 0.05
    t0 = clock()
    assert bus.ping(1) is True and clock() - t0 >= 0.01


def test_noise_is_applied_and_seeded():
    bus1, _, _ = make_bus(noise_ticks=2.0, seed=5)
    bus2, _, _ = make_bus(noise_ticks=2.0, seed=5)
    a = [bus1.read_states([1])[1].position for _ in range(50)]
    b = [bus2.read_states([1])[1].position for _ in range(50)]
    assert a == b and len(set(a)) > 1 and all(abs(p - 2048) < 12 for p in a)


def test_dropped_replies_are_survived():
    bus, _, _ = make_bus(drop_prob=0.3, seed=1)
    counts = [len(bus.read_states(IDS)) for _ in range(200)]
    assert min(counts) < 6 and max(counts) == 6 and 0.55 < sum(counts) / (6 * 200) < 0.85


def test_corrupt_bytes_are_skipped_and_counted():
    bus, mock, _ = make_bus()
    good = protocol.build_packet(1, 0, bytes(6))
    bad = bytearray(good)
    bad[-1] ^= 0xFF
    junk = b'\x00\x13' + bytes(bad) + good
    assert [p[0] for p in bus._split_packets(junk)] == [1]
    assert bus.bad_packets == 1


def test_set_id_changes_the_address():
    bus, mock, _ = make_bus()
    assert bus.set_id(1, 9) is True
    assert bus.ping(9) is True and bus.ping(1) is False


def test_set_id_rejects_out_of_range():
    bus, _, _ = make_bus()
    with pytest.raises(ValueError):
        bus.set_id(1, 0)


def test_closed_transport_raises():
    bus, mock, _ = make_bus()
    bus.close()
    with pytest.raises(OSError):
        bus.ping(1)


def test_pyserial_is_not_imported_until_a_real_port_is_opened():
    code = ("import sys; sys.path.insert(0, %r); "
            "import so101_hardware.sts3215, so101_hardware.mock, "
            "so101_hardware.serial_transport; assert 'serial' not in sys.modules")
    here = os.path.dirname(os.path.abspath(__file__))
    subprocess.run(
        [sys.executable, '-c', code % os.path.join(here, '..')], check=True,
        env=dict(os.environ, PYTHONPATH=os.environ.get('PYTHONPATH', '')))


def test_fifty_hz_cycles_of_six_servos_lose_nothing():
    bus, mock, clock = make_bus(latency_s=0.001)
    for _ in range(1000):
        assert len(bus.read_states(IDS)) == 6
        bus.write_goals({i: 2048 for i in IDS})
        clock.advance(0.02)


def test_error_byte_of_a_response_is_kept_in_the_reading():
    bus, mock, _ = make_bus()
    assert all(s.error == 0 for s in bus.read_states(IDS).values())
    mock.errors[3] = protocol.ERR_OVERHEAT | protocol.ERR_OVERLOAD
    states = bus.read_states(IDS)
    assert states[3].error == protocol.ERR_OVERHEAT | protocol.ERR_OVERLOAD
    assert protocol.error_names(states[3].error) == ['overheat', 'overload']
    assert states[3].position == 2048   # エラーがあっても位置は読める
    assert all(states[i].error == 0 for i in IDS if i != 3)


def test_error_names():
    assert protocol.error_names(0) == []
    assert protocol.error_names(protocol.ERR_VOLTAGE) == ['voltage']
    assert protocol.error_names(64) == ['unknown']


def test_id_register_holds_the_servo_id_and_follows_set_id():
    bus, mock, _ = make_bus()
    for i in IDS:
        mock.write(protocol.read(i, protocol.REG_ID, 1))
        assert protocol.parse_status(mock.read(7, 0.1), expect_id=i)[2] == bytes([i])
    assert bus.set_id(1, 9) is True
    mock.write(protocol.read(9, protocol.REG_ID, 1))
    assert protocol.parse_status(mock.read(7, 0.1), expect_id=9)[2] == b'\x09'


def test_dead_time_delays_motion_but_replies_stay_immediate():
    bus, mock, clock = make_bus(tau_s=0.05, dead_time_s=0.03, max_speed_ticks_s=1e6)
    bus.set_torque([1], True)
    bus.write_goals({1: 3000})
    clock.advance(0.02)   # むだ時間（30 ms）の途中
    assert bus.ping(1) is True
    assert bus.read_states([1])[1].position == 2048   # 応答は返るが、まだ動いていない
    clock.advance(0.06)   # むだ時間を過ぎて、1 次遅れが τ=50 ms ぶん進んだ時点
    p = bus.read_states([1])[1].position
    assert 2048 + 0.5 * 952 < p < 3000
    clock.advance(1.0)
    assert abs(bus.read_states([1])[1].position - 3000) <= 1


def test_dead_time_keeps_position_until_the_delay_has_passed():
    bus, mock, clock = make_bus(tau_s=0.05, dead_time_s=0.1)
    bus.set_torque([1], True)
    bus.write_goals({1: 3000})
    for _ in range(9):   # 90 ms まで: むだ時間の内側では現在位置は変わらない
        clock.advance(0.01)
        assert bus.read_states([1])[1].position == 2048
    clock.advance(0.05)   # むだ時間を過ぎると動き出す
    assert bus.read_states([1])[1].position > 2048


# --- M-1: mock も目標の符号ビットを復号する -------------------------------------

def test_mock_goal_ticks_decodes_the_sign_bit():
    bus, mock, _ = make_bus()
    mock.write(protocol.write(
        1, protocol.REG_GOAL_POSITION,
        protocol.u16(protocol.encode_signed(-5))))
    assert mock.goal_ticks(1) == -5


# --- M-2: broadcast の WRITE は全台に適用され、応答は返らない -------------------

def test_broadcast_write_applies_to_all_servos_without_a_reply():
    bus, mock, _ = make_bus()
    packet = protocol.build_packet(protocol.BROADCAST_ID, protocol.INST_WRITE,
                                   bytes([protocol.REG_TORQUE_ENABLE, 1]))
    mock.write(packet)
    assert [mock.torque(i) for i in IDS] == [1] * 6
    assert mock.read(6, 0.05) == b''   # broadcast に応答はない


# --- mock の ID 変更は使用中の ID を上書きしない -------------------------------

def test_mock_id_change_does_not_erase_the_servo_using_the_id():
    bus, mock, _ = make_bus()
    mock.write(protocol.write(1, protocol.REG_ID, b'\x02'))   # 2 は別のサーボが使用中
    mock.read(6, 0.05)                                        # 応答を読み捨てる
    assert bus.ping(1) is True and bus.ping(2) is True        # どちらのサーボも残る
    assert sorted(bus.read_states([1, 2])) == [1, 2]
    mock.write(protocol.read(1, protocol.REG_ID, 1))
    assert protocol.parse_status(mock.read(7, 0.05), expect_id=1)[2] == b'\x01'   # ID も元のまま


# --- EEPROM ロック中は EEPROM 領域を書き換えない ------------------------------

def test_mock_eeprom_writes_are_ignored_while_locked():
    bus, mock, _ = make_bus()
    mock.write(protocol.write(1, protocol.REG_LOCK, b'\x01'))        # ロックする
    mock.read(6, 0.05)
    mock.write(protocol.write(1, protocol.REG_BAUD_RATE, b'\x04'))   # EEPROM 領域: 書けない
    mock.read(6, 0.05)
    mock.write(protocol.read(1, protocol.REG_BAUD_RATE, 1))
    assert protocol.parse_status(mock.read(7, 0.05), expect_id=1)[2] == b'\x00'
    mock.write(protocol.write(1, protocol.REG_TORQUE_ENABLE, b'\x01'))   # SRAM 側はロック中も書ける
    mock.read(6, 0.05)
    assert mock.torque(1) == 1


def test_mock_eeprom_writes_work_again_after_unlock():
    bus, mock, _ = make_bus()
    mock.write(protocol.write(1, protocol.REG_LOCK, b'\x01'))
    mock.read(6, 0.05)
    mock.write(protocol.write(1, protocol.REG_BAUD_RATE, b'\x04'))
    mock.read(6, 0.05)
    mock.write(protocol.write(1, protocol.REG_LOCK, b'\x00'))        # 解除する
    mock.read(6, 0.05)
    mock.write(protocol.write(1, protocol.REG_BAUD_RATE, b'\x04'))
    mock.read(6, 0.05)
    mock.write(protocol.read(1, protocol.REG_BAUD_RATE, 1))
    assert protocol.parse_status(mock.read(7, 0.05), expect_id=1)[2] == b'\x04'


def test_mock_id_change_is_ignored_while_eeprom_locked():
    bus, mock, _ = make_bus()
    mock.write(protocol.write(1, protocol.REG_LOCK, b'\x01'))   # ロックする
    mock.read(6, 0.05)
    mock.write(protocol.write(1, protocol.REG_ID, b'\x09'))     # ID は EEPROM 領域: ロック中は効かない
    mock.read(6, 0.05)                                          # 応答を読み捨てる
    assert bus.ping(1) is True and bus.ping(9) is False         # 宛先は元の ID のまま
    mock.write(protocol.read(1, protocol.REG_ID, 1))
    assert protocol.parse_status(mock.read(7, 0.05), expect_id=1)[2] == b'\x01'   # ID も元のまま
# --- 引数が足りない指令を mock は無視する（実機は応答せず、例外にもならない） ---

def test_mock_ignores_a_read_with_missing_params():
    bus, mock, _ = make_bus()
    mock.write(protocol.build_packet(1, protocol.INST_READ))            # 引数なし
    mock.write(protocol.build_packet(1, protocol.INST_READ, b'\x38'))   # 読む長さがない
    assert mock.read(6, 0.05) == b''                                     # 応答は返らない


def test_mock_ignores_a_write_without_data():
    bus, mock, _ = make_bus()
    mock.write(protocol.build_packet(1, protocol.INST_WRITE, bytes([protocol.REG_TORQUE_ENABLE])))
    assert mock.torque(1) == 0 and mock.read(6, 0.05) == b''   # 書かれず、応答も返らない


def test_mock_ignores_sync_packets_with_missing_params():
    bus, mock, _ = make_bus()
    mock.write(protocol.build_packet(protocol.BROADCAST_ID, protocol.INST_SYNC_READ, b'\x38'))
    mock.write(protocol.build_packet(protocol.BROADCAST_ID, protocol.INST_SYNC_WRITE, b'\x28'))
    assert mock.read(6, 0.05) == b''


def test_mock_ignores_a_broadcast_write_without_an_address():
    bus, mock, _ = make_bus()
    mock.write(protocol.build_packet(protocol.BROADCAST_ID, protocol.INST_WRITE))
    assert [mock.torque(i) for i in IDS] == [0] * 6 and mock.read(6, 0.05) == b''
