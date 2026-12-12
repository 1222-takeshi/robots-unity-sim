import math

import pytest

from quadruped_hardware import calibration
from quadruped_hardware.driver import IoStallError, OutOfRangeError, QuadrupedDriver
from quadruped_hardware.mock import MockBus
from helpers import NAMES, TEMPLATE, FakeClock, joints, make_bus

DT = 0.02
CENTER = {'fl_hip_pitch': 307, 'fl_knee': 250}   # rad 0 のカウント（較正のテストと同値）


def make(**kw):
    bus, clock = make_bus(tau_s=0.02, **kw.pop('mock', {}))
    kw.setdefault('max_velocity_rad_s', 100.0)   # 歩み寄せを速く（速度制限の試験だけ別に指定）
    kw.setdefault('command_timeout_s', 0.5)
    drv = QuadrupedDriver(bus, joints(), nominal_dt_s=DT, clock=clock, **kw)
    return drv, bus, clock


def run(drv, clock, seconds, cmd=None):
    """cmd = (names, positions) を毎周期送り続ける（指令が途切れると安全状態に入るため）。"""
    state = None
    for _ in range(int(seconds / DT)):
        if cmd:
            drv.command(*cmd)
        state = drv.step()
        clock.advance(DT)
    return state


def test_start_keeps_output_off_until_the_first_command():
    drv, bus, clock = make()
    drv.start()
    state = run(drv, clock, 0.5)
    assert bus.output_enabled is False
    assert set(state) == set(NAMES)
    assert all(p == pytest.approx(0.0) for p, _ in state.values())


def test_first_command_writes_the_current_position_then_enables_output():
    drv, bus, clock = make()
    drv.start()
    drv.command(['fl_hip_pitch'], [0.3])
    drv.step()
    assert bus.output_enabled is True
    first = bus.written[0][1]   # 出力を入れる直前に書いた現在位置
    assert first['fl_hip_pitch'] == CENTER['fl_hip_pitch']
    assert first['fl_knee'] == CENTER['fl_knee']
    state = run(drv, clock, 0.5, cmd=(['fl_hip_pitch'], [0.3]))
    assert state['fl_hip_pitch'][0] == pytest.approx(0.3, abs=0.01)


def test_unknown_and_nonfinite_commands_are_discarded():
    drv, bus, clock = make()
    drv.start()
    accepted, ignored = drv.command(
        ['nope', 'fl_hip_pitch', 'fr_knee'],
        [0.1, math.nan, math.inf])
    assert accepted == [] and ignored == ['nope', 'fl_hip_pitch', 'fr_knee']
    assert drv.last_cmd_t is None
    run(drv, clock, 0.2)
    assert bus.output_enabled is False   # 捨てた指令は出力を入れる契機にならない


def test_stale_stamp_is_discarded_as_a_whole():
    drv, bus, clock = make()
    drv.start()
    accepted, ignored = drv.command(['fl_hip_pitch'], [0.3], stamp_age_s=10.0)
    assert accepted == [] and ignored == ['fl_hip_pitch']
    run(drv, clock, 0.2)
    assert bus.output_enabled is False


def test_targets_are_clamped_to_the_calibrated_range():
    drv, _, _ = make()
    drv.start()
    drv.command(['fl_hip_pitch'], [10.0])
    assert drv.target['fl_hip_pitch'] == joints()[0].max_rad


def test_velocity_limit_steps_the_goal():
    drv, _, _ = make(max_velocity_rad_s=0.1)
    drv.start()
    drv.command(['fl_hip_pitch'], [1.0])
    drv.step()   # 最初の周期は dt = nominal_dt_s
    assert drv.goal['fl_hip_pitch'] == pytest.approx(0.1 * DT)


def test_timeout_enters_the_safe_state_and_holds():
    drv, bus, clock = make()
    drv.start()
    drv.command(['fl_hip_pitch'], [0.3])
    run(drv, clock, 0.3)   # 指令はここまで。以後は送らない
    assert not drv.in_safe_state
    state = run(drv, clock, 0.5)   # command_timeout_s = 0.5 を超える
    assert drv.in_safe_state
    held = state['fl_hip_pitch'][0]
    state = run(drv, clock, 0.5)
    assert state['fl_hip_pitch'][0] == pytest.approx(held, abs=0.005)   # 現在位置の保持（仮の実装）
    drv.command(['fl_hip_pitch'], [0.0])   # 新しい指令で安全状態を抜ける
    assert not drv.in_safe_state


def test_out_of_range_start_is_refused():
    import yaml
    data = yaml.safe_load(open(TEMPLATE))
    data['joints'][0]['min_rad'] = 0.1   # fl_hip_pitch の初期位置 0.0 が範囲外
    js = calibration.parse(data)
    clock = FakeClock()
    bus = MockBus(js, tau_s=0.02, clock=clock)
    drv = QuadrupedDriver(bus, js, nominal_dt_s=DT, clock=clock)
    drv.start()
    drv.command(['fl_hip_pitch'], [0.5])
    with pytest.raises(OutOfRangeError):
        drv.step()
    assert bus.output_enabled is False


def test_write_failure_is_an_io_fault_and_latches():
    drv, bus, _ = make()
    drv.start()
    bus.fail_writes = True
    drv.command(['fl_hip_pitch'], [0.3])
    with pytest.raises(IoStallError):
        drv.step()
    assert drv.io_fault is not None and drv.output_on is False
    with pytest.raises(IoStallError):   # 自動では再開しない
        drv.step()


def test_slow_io_is_an_io_fault():
    class SlowBus(MockBus):
        def read_states(self):
            self.clock.advance(0.1)   # 周期の 2 倍（0.04 s）を超える I/O
            return super().read_states()

    clock = FakeClock()
    bus = SlowBus(joints(), tau_s=0.02, clock=clock)
    drv = QuadrupedDriver(bus, joints(), nominal_dt_s=DT, clock=clock)
    with pytest.raises(IoStallError):
        drv.start()


def test_shutdown_turns_output_off():
    drv, bus, clock = make()
    drv.start()
    run(drv, clock, 0.2, cmd=(['fl_hip_pitch'], [0.3]))
    assert bus.output_enabled is True
    drv.shutdown()
    assert bus.output_enabled is False and bus.closed is True
