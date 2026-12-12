import pytest

from helpers import NAMES, joints, make_bus

DT = 0.02


def run(bus, clock, seconds):
    state = None
    for _ in range(int(seconds / DT)):
        clock.advance(DT)
        state = bus.read_states()
    return state


def test_mock_starts_at_the_center_with_output_off():
    bus, _ = make_bus()
    state = bus.read_states()
    assert set(state) == set(NAMES)
    assert all(p == 0.0 for p, _ in state.values())
    assert bus.output_enabled is False
    assert bus.state_kind == 'model_truth'


def test_no_motion_while_output_is_off():
    bus, clock = make_bus(tau_s=0.02)
    j = joints()[0]
    bus.write_goals({j.name: j.to_counts(0.5)})
    state = run(bus, clock, 1.0)
    assert state[j.name][0] == 0.0   # 出力 OFF の間は目標へ向かわない


def test_first_order_lag_reaches_the_goal():
    bus, clock = make_bus(tau_s=0.02)
    j = joints()[0]
    bus.set_output_enabled(True)
    bus.write_goals({j.name: j.to_counts(0.5)})
    state = run(bus, clock, 0.5)
    # 目標はカウントへ量子化された角度（to_rad(to_counts(0.5))）に一致する
    assert state[j.name][0] == pytest.approx(j.to_rad(j.to_counts(0.5)), abs=0.005)
    assert bus.goal_counts(j.name) == j.to_counts(0.5)
    assert bus.true_position(j.name) == pytest.approx(state[j.name][0])


def test_dead_time_delays_the_motion():
    bus, clock = make_bus(tau_s=0.01, dead_time_s=0.2)
    j = joints()[0]
    bus.set_output_enabled(True)
    bus.write_goals({j.name: j.to_counts(0.5)})
    state = run(bus, clock, 0.1)   # むだ時間の中: 新しい目標へは動かない
    # （中心カウントの量子化で最大 1 カウントぶんは動きうる）
    assert state[j.name][0] == pytest.approx(0.0, abs=0.008)
    state = run(bus, clock, 0.5)
    assert state[j.name][0] == pytest.approx(j.to_rad(j.to_counts(0.5)), abs=0.005)


def test_fail_writes_raise_oserror():
    bus, _ = make_bus()
    bus.fail_writes = True
    with pytest.raises(OSError):
        bus.write_goals({'fl_hip_pitch': 307})
    with pytest.raises(OSError):
        bus.set_output_enabled(True)
