"""R-02 の「動き」の試験を 2 輪車両・倒立二輪の mock のモデルにも課す（L・τ は機種ごと）。

基準は SO-101 の R-02（0.5 rad のステップ、2.0 s 後の誤差 ≤ 0.5°）を比に直した値: 誤差 ≤ ステップの 0.5°/0.5 rad = 1.75%。
むだ時間 L ±20 ms（変化が目標の 2% を超えた最初の時刻 − 指令時刻、線形補間）、雑音 σ ±20%（n ≥ 500）。
"""
import math
import statistics

import pytest

from sim2real_drivers.diffdrive import DiffDriveCore, MockWheelBus
from sim2real_drivers.models import FirstOrderDelay
from sim2real_drivers.pendulum import MockPendulumBus, PendulumCore

STEP_TOL = math.radians(0.5) / 0.5
DT = 0.02


def run_step(model, step=1.0, t_end=2.0, t_cmd=0.1):
    ts, ys = [], []
    n = int(round(t_end / DT))
    for k in range(n + 1):
        t = k * DT
        model.update(t, step if t >= t_cmd else 0.0)
        ts.append(t)
        ys.append(model.read(t))
    return ts, ys


def dead_time(ts, ys, step, t_cmd):
    thr = 0.02 * step
    for i in range(1, len(ts)):
        if abs(ys[i]) > thr:
            frac = (thr - abs(ys[i - 1])) / (abs(ys[i]) - abs(ys[i - 1]))
            return ts[i - 1] + frac * DT - t_cmd
    return math.inf


@pytest.mark.parametrize('tau,dead', [(0.1, 0.05), (0.02, 0.01), (0.05, 0.03)])
def test_step_settles_and_dead_time_matches(tau, dead):
    m = FirstOrderDelay(tau, dead)
    ts, ys = run_step(m, t_end=2.0)
    assert abs(ys[-1] - 1.0) <= STEP_TOL
    # 立ち上がりが 2% を超える時刻はむだ時間 + 一次遅れの 2% 到達（-tau*ln(0.98)）
    expected = dead + (-tau * math.log(1 - 0.02))
    assert dead_time(ts, ys, 1.0, 0.1) == pytest.approx(expected, abs=0.02)


def test_noise_std_within_20_percent():
    sigma = 0.1
    m = FirstOrderDelay(0.05, 0.03, noise_std=sigma, seed=3)
    m.update(0.0, 0.0)
    samples = [m.read(k * DT) for k in range(600)]
    assert statistics.pstdev(samples) == pytest.approx(sigma, rel=0.2)


def test_quantization_is_one_step_grid():
    q = 2 * math.pi / 4096
    m = FirstOrderDelay(0.05, 0.0, quantum=q)
    m.update(0.0, 0.5)
    y = m.read(1.0)
    assert abs(y / q - round(y / q)) < 1e-9


def test_invalid_parameters_rejected():
    for kw in (dict(tau_s=0.0), dict(tau_s=-1.0), dict(tau_s=0.1, dead_s=-0.1)):
        with pytest.raises(ValueError):
            FirstOrderDelay(**kw)


def test_diffdrive_mock_step_response_through_core():
    core = DiffDriveCore(MockWheelBus(0.1, 0.05), clock=lambda: 0.0)
    ts, vx = [], []
    for k in range(101):
        t = k * DT
        core.guard.clock = lambda t=t: t
        if t >= 0.1:
            core.command(['linear_x', 'angular_z'], [0.3, 0.0])
        vx.append(core.tick(t)['vx'])
        ts.append(t)
    assert vx[-1] == pytest.approx(0.3, abs=0.3 * STEP_TOL + 1e-3)
    assert dead_time(ts, vx, 0.3, 0.1) == pytest.approx(0.05 + 0.1 * -math.log(0.98), abs=0.02)


def test_pendulum_mock_effort_step_through_core():
    bus = MockPendulumBus(0.02, 0.01)
    core = PendulumCore(bus, clock=lambda: 0.0, max_effort=1.0)
    ys, ts = [], []
    for k in range(101):
        t = k * 0.01
        core.guard.clock = lambda t=t: t
        if t >= 0.1:
            core.command(['left', 'right'], [0.2, 0.2])
        ys.append(core.tick(t)['el'])
        ts.append(t)
    assert ys[-1] == pytest.approx(0.2, abs=0.2 * STEP_TOL + 1e-3)
