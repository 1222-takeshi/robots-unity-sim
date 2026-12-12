"""R-03: STS3215 のプロトコルが擬似バス（pty、transport=serial）で通る。レジスタ値は「想定」（実バスの性能は R-19）。"""
import os
import time

import pytest

from helpers import IDS
from pty_servo import PtyServo
from so101_hardware import protocol
from so101_hardware.serial_transport import SerialTransport
from so101_hardware.sts3215 import STS3215Bus


@pytest.fixture
def rig():
    servo = PtyServo(IDS)
    bus = STS3215Bus(SerialTransport(servo.path, 1000000))
    yield servo, bus
    bus.close()
    servo.close()


def read_goal_register(servo, bus, sid):
    """raw READ を pty 経由で送り、応答を復号する。"""
    bus.transport.reset_input_buffer()
    bus.transport.write(protocol.read(sid, protocol.REG_GOAL_POSITION, 2))
    data = bus.transport.read(protocol.status_length(2), 0.2)
    return protocol.from_u16(protocol.parse_status(data, expect_id=sid)[2])


# --- 正常系 20 ケース以上 --------------------------------------------------------------------------
@pytest.mark.parametrize('sid', IDS)
def test_normal_ping(rig, sid):
    assert rig[1].ping(sid)


@pytest.mark.parametrize('sid', IDS)
def test_normal_single_servo_read(rig, sid):
    r = rig[1].read_states([sid])
    assert set(r) == {sid} and r[sid].position == 2048


@pytest.mark.parametrize('sid', IDS)
def test_normal_goal_write_and_register_readback(rig, sid):
    servo, bus = rig
    bus.write_goals({sid: 2100 + sid})
    deadline = time.monotonic() + 1.0   # pty 側は非同期に処理する。固定の待ちは負荷で間に合わない
    got = read_goal_register(servo, bus, sid)
    while got != 2100 + sid and time.monotonic() < deadline:
        time.sleep(0.02)
        got = read_goal_register(servo, bus, sid)
    assert got == 2100 + sid


def test_normal_sync_read_all_six(rig):
    r = rig[1].read_states(IDS)
    assert set(r) == set(IDS) and all(v.position == 2048 for v in r.values())


def wait_until(cond, timeout=1.0):
    """pty 側は非同期に処理する。固定の待ちは負荷で間に合わない。"""
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.02)
    return cond()


def test_normal_torque_on_off_registers(rig):
    servo, bus = rig
    bus.set_torque(IDS, True)
    assert wait_until(lambda: all(servo.mock.torque(i) == 1 for i in IDS))
    bus.set_torque(IDS, False)
    assert wait_until(lambda: all(servo.mock.torque(i) == 0 for i in IDS))


def test_normal_ping_of_absent_id_is_false(rig):
    assert rig[1].ping(9) is False


def read_ok_then_clean(servo, bus, fault_key=None, fault_value=True, n_faulty=1):
    """異常を注入して読み、(異常中の結果のリスト, 異常解除後 10 s 以内に全 6 台が読めるまでの秒数) を返す。"""
    if fault_key:
        servo.faults[fault_key] = fault_value
    during = [bus.read_states(IDS) for _ in range(n_faulty)]
    for k in ('delay_s', 'split', 'concat', 'silent_until'):
        servo.faults.pop(k, None)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 10.0:
        if len(bus.read_states(IDS)) == 6:
            return during, time.monotonic() - t0
    return during, None


def never_wrong(results):
    """どの結果も、全てのサーボが静止(2048)の想定値であること（誤った状態を出力しない）。"""
    return all(r.position == 2048 for res in results for r in res.values())


@pytest.mark.parametrize('fault', ['bad_checksum_next', 'bad_length_next', 'wrong_id_next', 'drop_next', 'partial_next', 'stale_next'])
def test_fault_injected_replies_never_give_wrong_state_and_recover(rig, fault):
    servo, bus = rig
    during, recovered = read_ok_then_clean(servo, bus, fault, 3, n_faulty=3)
    assert never_wrong(during)
    assert recovered is not None and recovered <= 10.0


def test_fault_split_reply_still_decodes(rig):
    servo, bus = rig
    servo.faults['split'] = True
    for _ in range(5):
        r = bus.read_states(IDS)
        assert set(r) == set(IDS) and all(v.position == 2048 for v in r.values())


def test_fault_concatenated_reply_decodes(rig):
    servo, bus = rig
    servo.faults['concat'] = True
    for _ in range(5):
        assert len(bus.read_states(IDS)) == 6


def test_fault_delay_50ms_no_wrong_state_and_recovers(rig):
    servo, bus = rig
    during, recovered = read_ok_then_clean(servo, bus, 'delay_s', 0.05, n_faulty=3)
    assert never_wrong(during)
    assert recovered is not None and recovered <= 10.0


def test_fault_no_response_then_reconnect(rig):
    """通信断（USB の再接続のまね）: 一定時間 無応答 → 復帰。"""
    servo, bus = rig
    during, recovered = read_ok_then_clean(servo, bus, 'silent_until', time.monotonic() + 1.0, n_faulty=3)
    assert all(len(d) == 0 for d in during)
    assert recovered is not None and recovered <= 10.0


def test_fault_hard_disconnect_ends_in_error_not_in_wrong_state(rig):
    servo, bus = rig
    servo.close_master()
    time.sleep(0.1)
    try:
        r = bus.read_states(IDS)
        outcome = ('empty' if not r else 'wrong')
    except Exception as e:   # noqa: BLE001  切断は例外(fault)として現れてよい。pyserial は termios.error(OSError ではない)を出す
        outcome = 'fault'
        print('disconnect raised', type(e).__mro__[:2])
    assert outcome in ('empty', 'fault')


# --- 1 周期の処理時間（Sync Read + Sync Write）---------------------------------------------------------
def cycle_stats(cycles, period=0.02):
    servo = PtyServo(IDS)
    bus = STS3215Bus(SerialTransport(servo.path, 1000000))
    bus.set_torque(IDS, True)
    durations, starts, late = [], [], 0
    nxt = time.monotonic()
    for k in range(cycles):
        while time.monotonic() < nxt:
            time.sleep(0.0005)
        t0 = time.monotonic()
        bus.read_states(IDS)
        bus.write_goals({i: 2048 + (k % 50) for i in IDS})
        durations.append(time.monotonic() - t0)
        starts.append(t0)
        nxt += period
    bus.close()
    servo.close()
    gaps = [b - a for a, b in zip(starts, starts[1:])]
    late = sum(1 for g in gaps if g > 1.5 * period)
    durations.sort()
    return durations[int(0.99 * len(durations)) - 1], late, max(gaps)


def test_cycle_time_p99_and_start_interval_short_run():
    p99, late, worst = cycle_stats(int(os.environ.get('S2R_R03_SHORT', '1500')))
    assert p99 <= 0.010 and late == 0, f'p99={p99 * 1000:.2f} ms late={late} worst_gap={worst * 1000:.1f} ms'


@pytest.mark.skipif(os.environ.get('S2R_R03_FULL') != '1', reason='set S2R_R03_FULL=1 for 30000 cycles (50 Hz x 10 min)')
def test_cycle_time_full_30000_cycles():
    p99, late, worst = cycle_stats(30000)
    print(f'R-03 full: p99={p99 * 1000:.2f} ms late={late} worst_gap={worst * 1000:.1f} ms')
    assert p99 <= 0.010 and late == 0, f'p99={p99 * 1000:.2f} ms late={late} worst_gap={worst * 1000:.1f} ms'
