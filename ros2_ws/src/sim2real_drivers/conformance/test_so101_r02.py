"""R-02: レジスタ再現 mock の応答が設定どおり（SO-101）。"""
import math
import statistics

import pytest

from helpers import IDS, RAD_PER_TICK, mock_bus, read_register
from so101_hardware import protocol

DT = 0.02


def goal_write(bus, ticks):
    bus.write_goals({i: ticks for i in IDS})


def test_r02_register_readback_and_torque_off_holds_position():
    bus, mock, clock = mock_bus(tau_s=0.05)
    assert all(bus.ping(i) for i in IDS)
    goal_write(bus, 2300)
    for i in IDS:
        assert protocol.from_u16(read_register(mock, i, protocol.REG_GOAL_POSITION, 2)) == 2300
    clock.advance(1.0)                           # トルク OFF の間は動かない
    pos = bus.read_states(IDS)
    assert all(pos[i].position == 2048 for i in IDS)
    bus.set_torque(IDS, True)
    clock.advance(1.0)
    assert all(abs(bus.read_states(IDS)[i].position - 2300) <= 1 for i in IDS)


def test_r02_position_is_one_count_steps():
    bus, mock, clock = mock_bus(tau_s=0.05)
    bus.set_torque(IDS, True)
    goal_write(bus, 2100)
    seen = set()
    for _ in range(50):
        clock.advance(0.01)
        seen |= {r.position for r in bus.read_states(IDS).values()}
    assert all(isinstance(p, int) for p in seen) and 0.0878 < math.degrees(RAD_PER_TICK) < 0.0880


def run_step(**mock_kw):
    bus, mock, clock = mock_bus(tau_s=0.05, **mock_kw)
    bus.set_torque(IDS, True)
    t0 = clock.t
    step_ticks = round(0.5 / RAD_PER_TICK)
    goal_write(bus, 2048 + step_ticks)
    ts, ys = [], []
    for _ in range(int(2.0 / DT) + 1):
        r = bus.read_states(IDS)
        ts.append(clock.t - t0)
        ys.append({i: (r[i].position - 2048) * RAD_PER_TICK for i in r})
        clock.advance(DT)
    return ts, ys


def test_r02_step_error_after_2s_within_half_degree():
    _, ys = run_step()
    last = ys[-1]
    assert len(last) == 6
    assert all(abs(last[i] - 0.5) <= math.radians(0.5) for i in IDS), {i: math.degrees(last[i] - 0.5) for i in IDS}


def test_r02_dead_time_30ms_plus_minus_20ms():
    """むだ時間 L=30 ms を設定できること。変化が目標の 2% を超えた最初の時刻 − 指令時刻（線形補間）が L±20 ms。

    むだ時間は mock の dead_time_s（目標位置の指令が現在位置の動きに効き始めるまでの遅れ）で設定する。
    latency_s は応答が読めるまでの遅れで別物（30 ms を入れるとバスの読み取り上限 20 ms を超え、応答自体が観測できない）。
    """
    def dead(**kw):
        ts, ys = run_step(**kw)
        thr = 0.02 * 0.5
        for i in range(1, len(ts)):
            if ys[i].get(1) is not None and abs(ys[i][1]) > thr:
                prev = abs(ys[i - 1].get(1, 0.0))
                return ts[i - 1] + (thr - prev) / (abs(ys[i][1]) - prev) * DT
        return None
    with_dead_time, without = dead(dead_time_s=0.03), dead()
    note = f'dead_time_s=0.03 -> {with_dead_time}, no setting -> {without} (s)'
    assert with_dead_time is not None, 'no change above 2% within 2 s; ' + note
    # 一次遅れ(τ=50 ms)だけの立ち上がり時間 = -τ ln(0.98) ≈ 1 ms を含む。基準は L ±20 ms
    assert abs(with_dead_time - 0.030) <= 0.020, note


def test_r02_noise_sigma_0p1deg_within_20_percent():
    sigma_ticks = math.radians(0.1) / RAD_PER_TICK
    from so101_hardware.mock import MockTransport
    from so101_hardware.sts3215 import STS3215Bus
    from helpers import FakeClock
    clk = FakeClock()
    mk = MockTransport(ids=IDS, clock=clk, sleep=clk.sleep, tau_s=0.05, noise_ticks=sigma_ticks, seed=5)
    b = STS3215Bus(mk, clock=clk)
    samples = []
    for _ in range(600):
        samples.append(b.read_states(IDS)[1].position * RAD_PER_TICK)
        clk.advance(DT)
    std_deg = math.degrees(statistics.pstdev(samples))
    assert 0.1 * 0.8 <= std_deg <= 0.1 * 1.2, f'std {std_deg:.4f} deg'
