"""R-08 (a): DDS を使わない固定刻みの harness で、同じ bag を 3 回 → 件数が等しく全要素がビット一致。"""
import pytest

from sim2real_bringup import replay
from sim2real_drivers.diffdrive import DiffDriveCore, MockWheelBus
from sim2real_drivers.pendulum import MockPendulumBus, PendulumCore


def diffdrive_run(events, dt=0.02, t_end=3.0):
    clock = replay.SimClock()
    core = DiffDriveCore(MockWheelBus(0.1, 0.05, noise_std=0.01, seed=7), clock=clock)
    return replay.run_harness(lambda n, v: core.command(n, v), core.tick, clock, events, dt, t_end)


def pendulum_run(events, dt=0.01, t_end=3.0):
    clock = replay.SimClock()
    core = PendulumCore(MockPendulumBus(0.02, 0.01, noise_std=0.001, initial_pitch=0.02, seed=7), clock=clock)
    return replay.run_harness(lambda n, v: core.command(n, v), core.tick, clock, events, dt, t_end)


DD_EVENTS = [(0.1 * k, ['linear_x', 'angular_z'], [0.2 + 0.01 * k, 0.1 * (k % 3)]) for k in range(20)]
PE_EVENTS = [(0.05 * k, ['left', 'right'], [0.02 * (k % 5), 0.02 * (k % 5)]) for k in range(40)]


@pytest.mark.parametrize('run,events', [(diffdrive_run, DD_EVENTS), (pendulum_run, PE_EVENTS)])
def test_three_runs_are_bit_identical(run, events):
    runs = [run(events) for _ in range(3)]
    assert len({len(r) for r in runs}) == 1
    assert runs[0] == runs[1] == runs[2]
    assert len({replay.digest(r) for r in runs}) == 1


def test_different_input_gives_different_digest():
    a = replay.digest(diffdrive_run(DD_EVENTS))
    b = replay.digest(diffdrive_run(DD_EVENTS[:-1]))
    assert a != b
