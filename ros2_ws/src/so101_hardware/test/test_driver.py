import math

import pytest

from so101_hardware.driver import ArmDriver, IoStallError, MissingServoError, OutOfRangeError
from helpers import joints, make_bus

NAMES = [j.name for j in joints()]


def make(**kw):
    bus, mock, clock = make_bus(tau_s=0.02, max_speed_ticks_s=1e6, **kw.pop('mock', {}))
    drv = ArmDriver(bus, joints(), clock=clock, **kw)
    return drv, mock, clock


def run(drv, clock, seconds, dt=0.02, cmd=None):
    """cmd = (names, positions) を毎周期送り続ける（指令が途切れると保持に入るため、動かす試験では送り続ける）。"""
    state = None
    for _ in range(int(seconds / dt)):
        if cmd:
            drv.command(*cmd)
        state = drv.step()
        clock.advance(dt)
    return state


def test_start_fails_naming_the_missing_servo():
    drv, mock, _ = make(mock={'missing_ids': [3]})
    with pytest.raises(MissingServoError) as e:
        drv.start()
    assert e.value.missing == [3] and 'servo id(s) 3' in str(e.value)
    assert mock.torque(1) == 0   # 起動に失敗してもトルクは入らない


def test_start_reports_all_missing_ids():
    drv, _, _ = make(mock={'missing_ids': [2, 6]})
    with pytest.raises(MissingServoError) as e:
        drv.start()
    assert e.value.missing == [2, 6]


def test_torque_stays_off_until_the_first_command():
    drv, mock, clock = make()
    drv.start()
    state = run(drv, clock, 0.5)
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and set(state) == set(NAMES)
    assert state['shoulder_pan'][0] == pytest.approx(0.0, abs=0.002)


def test_command_moves_the_joint_to_the_target():
    drv, mock, clock = make()
    drv.start()
    state = run(drv, clock, 1.0, cmd=(['elbow_flex'], [0.5]))
    assert state['elbow_flex'][0] == pytest.approx(0.5, abs=0.003)
    assert state['shoulder_pan'][0] == pytest.approx(0.0, abs=0.003)   # 指令のない関節は動かない
    assert all(mock.torque(i) == 1 for i in range(1, 7))


def test_torque_is_enabled_with_the_current_position_as_the_goal():
    bus, mock, clock = make_bus(
        start_ticks={1: 1000, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2048},
        tau_s=0.02)
    drv = ArmDriver(bus, joints(), clock=clock)
    drv.start()
    drv.command(['gripper'], [0.1])
    drv.step()
    assert mock.goal_ticks(1) == 1000   # 飛び出さない: 指令のない関節は今の位置のまま
    assert mock.torque(1) == 1


def test_torque_is_refused_when_a_joint_starts_outside_the_calibrated_range():
    # shoulder_pan の範囲は ±1.92 rad（ticks 3300 が上端）。ticks 4000 は約 2.99 rad で範囲外
    bus, mock, clock = make_bus(
        start_ticks={1: 4000, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2048},
        tau_s=0.02)
    drv = ArmDriver(bus, joints(), clock=clock)
    drv.start()
    drv.command(['gripper'], [0.1])
    with pytest.raises(OutOfRangeError, match='shoulder_pan'):
        drv.step()
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and not drv.torque_on
    assert mock.goal_ticks(1) != 3300   # 境界への書き込み（クランプ）をしていない
    with pytest.raises(OutOfRangeError):   # 指令が続いても入れない
        drv.step()
    assert all(mock.torque(i) == 0 for i in range(1, 7))


def test_torque_is_enabled_when_a_joint_sits_exactly_on_the_limit():
    j = joints()[0]
    edge = j.to_ticks(j.max_rad)
    bus, mock, clock = make_bus(
        start_ticks={1: edge, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2048},
        tau_s=0.02)
    drv = ArmDriver(bus, joints(), clock=clock)
    drv.start()
    drv.command(['gripper'], [0.1])
    drv.step()
    assert mock.torque(1) == 1


def test_fresh_state_leaves_out_joints_that_were_not_read():
    drv, mock, clock = make()
    drv.start()
    run(drv, clock, 0.1)
    mock.missing.add(2)
    state = run(drv, clock, 0.1)
    assert 'shoulder_lift' in state                       # step() は直前の値を返す
    fresh = drv.fresh_state(state)
    assert 'shoulder_lift' not in fresh and set(fresh) == set(NAMES) - {'shoulder_lift'}
    mock.missing.discard(2)
    assert set(drv.fresh_state(run(drv, clock, 0.04))) == set(NAMES)


def test_target_is_clamped_to_calibration_limits():
    drv, _, clock = make()
    drv.start()
    state = run(drv, clock, 2.0, cmd=(['gripper'], [5.0]))
    assert state['gripper'][0] == pytest.approx(1.74533, abs=0.003)


def test_max_velocity_limits_the_goal_slew():
    drv, mock, clock = make(max_velocity_rad_s=0.5)
    drv.start()
    cmd = (['shoulder_pan'], [1.5])
    state = run(drv, clock, 1.0, cmd=cmd)
    assert 0.4 < state['shoulder_pan'][0] < 0.55
    state = run(drv, clock, 2.5, cmd=cmd)
    assert state['shoulder_pan'][0] == pytest.approx(1.5, abs=0.01)


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
def test_non_finite_commands_are_discarded(bad):
    drv, mock, clock = make()
    drv.start()
    accepted, ignored = drv.command(['elbow_flex'], [bad])
    assert accepted == [] and ignored == ['elbow_flex']
    run(drv, clock, 0.3)
    assert mock.torque(3) == 0   # 有効な指令がないので、トルクも入らない


def test_unknown_names_are_ignored_and_known_ones_applied():
    drv, _, clock = make()
    drv.start()
    accepted, ignored = drv.command(['foo', 'gripper'], [1.0, 0.6])
    assert accepted == ['gripper'] and ignored == ['foo']
    assert run(drv, clock, 1.0, cmd=(['foo', 'gripper'], [1.0, 0.6]))[
        'gripper'][0] == pytest.approx(0.6, abs=0.003)


def test_command_timeout_holds_the_current_position():
    drv, mock, clock = make(command_timeout_s=0.5, max_velocity_rad_s=0.4)
    drv.start()
    run(drv, clock, 0.3, cmd=(['shoulder_pan'], [1.5]))   # 途中まで動く
    mid = drv.measured['shoulder_pan'][0]
    assert 0.0 < mid < 1.5
    state = run(drv, clock, 3.0)               # 指令が来ない: 0.5 s 後に今の位置で止まる
    assert (state['shoulder_pan'][0] < 0.5
            and abs(state['shoulder_pan'][0] - drv.target['shoulder_pan']) < 0.01)
    held = state['shoulder_pan'][0]
    assert run(drv, clock, 1.0)['shoulder_pan'][0] == pytest.approx(held, abs=0.003)


def test_a_new_command_after_a_timeout_resumes():
    drv, _, clock = make(command_timeout_s=0.2)
    drv.start()
    drv.command(['gripper'], [0.2])
    run(drv, clock, 1.0)                       # 途切れて保持に入る
    assert drv.holding
    assert run(drv, clock, 1.5, cmd=(['gripper'], [0.8]))[
        'gripper'][0] == pytest.approx(0.8, abs=0.01)


def test_a_silent_servo_keeps_its_last_value_and_counts_as_stale():
    drv, mock, clock = make()
    drv.start()
    run(drv, clock, 0.1)
    mock.missing.add(2)
    state = run(drv, clock, 0.2)
    assert ('shoulder_lift' in state and drv.stale['shoulder_lift'] >= 5
            and drv.stale['gripper'] == 0)
    mock.missing.discard(2)
    run(drv, clock, 0.04)
    assert drv.stale['shoulder_lift'] == 0


def test_shutdown_turns_torque_off_and_closes_the_bus():
    drv, mock, clock = make()
    drv.start()
    drv.command(['gripper'], [0.3])
    run(drv, clock, 0.2)
    assert mock.torque(6) == 1
    drv.shutdown()
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and mock.closed


def test_invalid_max_velocity_is_rejected():
    for v in (0, -1, float('inf'), float('nan')):
        with pytest.raises(ValueError):
            make(max_velocity_rad_s=v)


def test_velocity_is_reported_in_rad_per_s():
    drv, _, clock = make(max_velocity_rad_s=1.0)
    drv.start()
    cmd = (['shoulder_pan'], [1.0])
    run(drv, clock, 0.3, cmd=cmd)
    vs = []
    for _ in range(10):   # 目標が階段状に進むので、1 周期の値は揺れる。平均を見る
        run(drv, clock, 0.02, cmd=cmd)
        vs.append(drv.measured['shoulder_pan'][1])
    assert sum(vs) / len(vs) == pytest.approx(1.0, abs=0.15)
    assert math.isfinite(drv.measured['gripper'][1])


def test_torque_goal_keeps_the_raw_ticks_of_a_joint_just_outside_the_range():
    # shoulder_pan の上端は ticks 3300。3310 は範囲の外 0.016 rad で、許容（0.02 rad）の中
    bus, mock, clock = make_bus(
        start_ticks={1: 3310, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2048},
        tau_s=0.02)
    drv = ArmDriver(bus, joints(), clock=clock, max_velocity_rad_s=0.01)
    drv.start()
    drv.command(['gripper'], [0.1])
    drv.step()
    assert mock.torque(1) == 1 and mock.goal_ticks(1) == 3310   # 3300 へクランプしない
    for _ in range(5):   # 以後も 1 周期の上限（0.01 rad/s × 0.02 s）を超えて動かさない
        clock.advance(0.02)
        drv.command(['gripper'], [0.1])
        drv.step()
        assert 3310 - mock.goal_ticks(1) <= 1


def test_torque_waits_until_every_joint_is_read_in_this_cycle():
    drv, mock, clock = make()
    drv.start()
    mock.missing.add(2)   # 起動後に応答だけ失う（過去の位置は残っている）
    drv.command(['gripper'], [0.1])
    for _ in range(3):
        drv.step()
        clock.advance(0.02)
        drv.command(['gripper'], [0.1])
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and not drv.torque_on
    mock.missing.discard(2)
    drv.step()
    assert drv.torque_on and all(mock.torque(i) == 1 for i in range(1, 7))


def test_torque_uses_the_position_read_now_not_a_stale_one():
    bus, mock, clock = make_bus(tau_s=0.02)
    drv = ArmDriver(bus, joints(), clock=clock)
    drv.start()
    mock.servos[1].pos = 3000.0   # 起動後に手で動かした
    mock.missing.add(1)
    drv.command(['gripper'], [0.1])
    drv.step()
    assert mock.torque(1) == 0
    mock.missing.discard(1)
    clock.advance(0.02)
    drv.step()
    assert mock.torque(1) == 1 and mock.goal_ticks(1) == 3000   # 古い 2048 ではない


def test_a_command_with_a_stale_stamp_is_discarded():
    drv, mock, clock = make(command_timeout_s=0.5)
    drv.start()
    accepted, ignored = drv.command(['gripper'], [0.5], stamp_age_s=2.0)   # 2 s 前の stamp
    assert accepted == [] and ignored == ['gripper']
    assert drv.target == {} and drv.last_cmd_t is None   # 有効指令の値も受信時刻も更新しない
    run(drv, clock, 0.3)
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and not drv.torque_on   # トルク ON の契機にもしない


def test_a_stale_command_does_not_refresh_the_deadline():
    drv, mock, clock = make(command_timeout_s=0.5)
    drv.start()
    drv.command(['gripper'], [0.2])
    clock.advance(0.4)
    accepted, _ = drv.command(['gripper'], [0.8], stamp_age_s=2.0)   # 古い stamp: 捨てる
    assert accepted == [] and drv.target['gripper'] == pytest.approx(0.2)
    clock.advance(0.2)   # 有効な指令から 0.6 s（期限超過）。古い指令で延びていれば保持に入らない
    drv.step()
    assert drv.holding


def test_a_command_at_the_stamp_deadline_is_accepted():
    drv, _, clock = make(command_timeout_s=0.5)
    drv.start()
    accepted, ignored = drv.command(['gripper'], [0.3], stamp_age_s=0.5)   # 期限ちょうどは「期限より古い」ではない
    assert accepted == ['gripper'] and ignored == []
    accepted, ignored = drv.command(['gripper'], [0.3], stamp_age_s=0.51)
    assert accepted == [] and ignored == ['gripper']


def test_commands_with_fresh_and_future_stamps_are_applied():
    drv, mock, clock = make(command_timeout_s=0.5)
    drv.start()
    accepted, _ = drv.command(['gripper'], [0.4], stamp_age_s=-1.0)   # 時計のずれで未来になった stamp は古くない
    assert accepted == ['gripper']
    state = None
    for _ in range(50):
        drv.command(['gripper'], [0.4], stamp_age_s=0.1)
        state = drv.step()
        clock.advance(0.02)
    assert state['gripper'][0] == pytest.approx(0.4, abs=0.003)


# --- I/O の停止の検出（R-06(d) の前半。トルク OFF の書き込みとラッチは I-4） ------------------
#
# 判定の物差しは requirements.md R-06(d) の原文: 読み書きが周期の 2 倍を超えるハング・切断で検出し、
# 起点（注入した時刻）から 100 ms 以内。640 ms のような緩い値は使わない。

class HangingBus:
    """内側のバスを包み、指定した操作の前に時計を hang_s 進める（I/O が詰まったまね）。

    driver は自分の時計で I/O の所要時間を測るので、詰まった操作が戻った時点で検出できる。
    """

    def __init__(self, inner, clock, hang_on, hang_s):
        self.inner, self.clock, self.hang_on, self.hang_s = inner, clock, hang_on, hang_s

    def ping(self, servo_id):
        return self.inner.ping(servo_id)

    def read_states(self, ids):
        if self.hang_on == 'read':
            self.clock.advance(self.hang_s)
        return self.inner.read_states(ids)

    def write_goals(self, goals):
        if self.hang_on == 'write':
            self.clock.advance(self.hang_s)
        return self.inner.write_goals(goals)

    def set_torque(self, ids, enabled):
        return self.inner.set_torque(ids, enabled)

    def close(self):
        return self.inner.close()


def hanging_driver(hang_on, hang_s=0.06):
    bus, mock, clock = make_bus(tau_s=0.02, max_speed_ticks_s=1e6)
    drv = ArmDriver(HangingBus(bus, clock, hang_on, hang_s), joints(), clock=clock)
    drv.start()
    return drv, mock, clock


def test_a_read_that_hangs_past_two_periods_is_detected_within_100_ms_of_injection():
    drv, mock, clock = hanging_driver('read')   # 読みが 60 ms 詰まる（周期 20 ms の 2 倍超）
    t_inject = clock()
    with pytest.raises(IoStallError):
        drv.step()
    assert clock() - t_inject <= 0.1   # 起点は注入した時刻。検出は詰まった読みが戻った時点
    assert drv.io_fault and 'read' in drv.io_fault


def test_a_write_that_hangs_past_two_periods_is_detected_within_100_ms_of_injection():
    drv, mock, clock = hanging_driver('write')   # 書きが 60 ms 詰まる
    drv.command(['gripper'], [0.3])
    t_inject = clock()
    with pytest.raises(IoStallError):
        drv.step()
    assert clock() - t_inject <= 0.1
    assert drv.io_fault and 'write_goals' in drv.io_fault
    assert all(mock.torque(i) == 0 for i in range(1, 7))   # 書きが詰まった周期ではトルクは入っていない


def test_io_just_over_two_periods_is_detected_and_just_under_is_not():
    drv, mock, clock = hanging_driver('read', hang_s=0.04 + 1e-9)   # 2 倍をわずかに超える
    with pytest.raises(IoStallError):
        drv.step()
    drv2, mock2, clock2 = hanging_driver('read', hang_s=0.03)       # 2 倍未満なら検出しない
    drv2.step()
    assert drv2.io_fault is None


def test_a_disconnect_is_detected_once_no_servo_replies_for_more_than_two_periods():
    drv, mock, clock = make()
    drv.start()
    run(drv, clock, 0.1)
    for i in range(1, 7):
        mock.missing.add(i)   # 全台の切断を注入
    t_inject = clock()
    detected_at = None
    for _ in range(6):
        try:
            drv.step()
        except IoStallError:
            detected_at = clock()
            break
        clock.advance(0.02)
    assert detected_at is not None
    assert 2 * 0.02 < detected_at - t_inject <= 0.1   # 2 周期を超えてから、100 ms 以内に検出
    assert drv.io_fault and 'no reply' in drv.io_fault


def test_an_io_fault_does_not_recover_by_itself():
    drv, mock, clock = make()
    drv.start()
    for i in range(1, 7):
        mock.missing.add(i)
    with pytest.raises(IoStallError):
        for _ in range(6):
            drv.step()
            clock.advance(0.02)
    mock.missing.clear()   # バスが戻っても
    with pytest.raises(IoStallError):
        drv.step()         # 自動では再開しない（R-06(a): 再起動と real_enable が要る）


def test_io_time_is_measured_and_a_healthy_bus_is_not_flagged():
    drv, mock, clock = make()
    drv.start()
    run(drv, clock, 1.0, cmd=(['gripper'], [0.5]))
    assert drv.io_fault is None and 0.0 <= drv.last_io_s <= 2 * drv.nominal_dt_s


# --- I/O の停止でトルク OFF とラッチ（R-06(d) の後半、R-06(a)） --------------------------------
#
# 判定の物差しは requirements.md R-06(d)・(a) の原文: I/O 停止を検出したら、起点（注入した時刻）から
# 100 ms 以内にトルク OFF の指令が出る。送れない切断は fault を出して終了する。検出した状態は
# ラッチし、自動再開しない。100 ms は指令の送出期限であり、物理停止の保証ではない（実機は R-19）。
# 640 ms のような緩い値は使わない。

class TorqueBus:
    """内側のバスを包み、set_torque の呼び出しを (時刻, enabled) で記録する。

    hang_on / hang_s: 指定した操作の前に時計を進める（I-3 の HangingBus と同じ注入）。
    fail_off: トルク OFF の書き込みで OSError を出す（送れない切断のまね）。
    """

    def __init__(self, inner, clock, hang_on=None, hang_s=0.0, fail_off=False):
        self.inner, self.clock = inner, clock
        self.hang_on, self.hang_s, self.fail_off = hang_on, hang_s, fail_off
        self.torque_calls = []   # (clock(), enabled)

    def ping(self, servo_id):
        return self.inner.ping(servo_id)

    def read_states(self, ids):
        if self.hang_on == 'read':
            self.clock.advance(self.hang_s)
        return self.inner.read_states(ids)

    def write_goals(self, goals):
        if self.hang_on == 'write':
            self.clock.advance(self.hang_s)
        return self.inner.write_goals(goals)

    def set_torque(self, ids, enabled):
        self.torque_calls.append((self.clock(), enabled))
        if self.fail_off and not enabled:
            raise OSError('bus is gone')
        return self.inner.set_torque(ids, enabled)

    def close(self):
        return self.inner.close()

    def off_calls(self):
        return [t for t, enabled in self.torque_calls if not enabled]


def fault_driver(**kw):
    bus, mock, clock = make_bus(tau_s=0.02, max_speed_ticks_s=1e6)
    wrap = TorqueBus(bus, clock, **kw)
    drv = ArmDriver(wrap, joints(), clock=clock)
    drv.start()
    return drv, wrap, mock, clock


def test_a_read_hang_turns_torque_off_within_100_ms_of_injection():
    drv, wrap, mock, clock = fault_driver(hang_on='read')
    run(drv, clock, 0.2, cmd=(['gripper'], [0.3]))
    assert all(mock.torque(i) == 1 for i in range(1, 7)) and drv.torque_on
    wrap.hang_s = 0.06   # 読みが 60 ms 詰まる（周期の 2 倍超。検出は詰まった読みが戻った時点）
    t_inject = clock()
    with pytest.raises(IoStallError):
        drv.step()
    offs = wrap.off_calls()
    assert len(offs) == 1 and offs[0] - t_inject <= 0.1   # OFF の指令は注入から 100 ms 以内に出る
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and not drv.torque_on


def test_a_write_hang_turns_torque_off_within_100_ms_of_injection():
    drv, wrap, mock, clock = fault_driver(hang_on='write')
    run(drv, clock, 0.2, cmd=(['gripper'], [0.3]))
    assert all(mock.torque(i) == 1 for i in range(1, 7)) and drv.torque_on
    wrap.hang_s = 0.06   # 書きが 60 ms 詰まる
    t_inject = clock()
    with pytest.raises(IoStallError):
        drv.step()
    offs = wrap.off_calls()
    assert len(offs) == 1 and offs[0] - t_inject <= 0.1
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and not drv.torque_on


def test_torque_off_is_sent_once_and_torque_never_comes_back_after_recovery():
    drv, wrap, mock, clock = fault_driver(hang_on='read')
    run(drv, clock, 0.2, cmd=(['gripper'], [0.3]))
    wrap.hang_s = 0.06
    with pytest.raises(IoStallError):
        drv.step()
    wrap.hang_s = 0.0   # バスが戻っても
    for _ in range(3):
        with pytest.raises(IoStallError):
            drv.step()   # 自動では再開しない（R-06(a): 再起動と real_enable が要る）
        clock.advance(0.02)
    assert len(wrap.off_calls()) == 1   # OFF の指令は検出時に 1 回だけ出る（ラッチ）
    assert all(mock.torque(i) == 0 for i in range(1, 7)) and not drv.torque_on


def test_a_disconnect_sends_torque_off_and_faults():
    drv, wrap, mock, clock = fault_driver()
    run(drv, clock, 0.2, cmd=(['gripper'], [0.3]))
    assert all(mock.torque(i) == 1 for i in range(1, 7)) and drv.torque_on
    for i in range(1, 7):
        mock.missing.add(i)   # 全台の切断を注入
    t_inject = clock()
    with pytest.raises(IoStallError):
        for _ in range(6):
            drv.step()
            clock.advance(0.02)
    offs = wrap.off_calls()
    assert len(offs) == 1 and offs[0] - t_inject <= 0.1
    assert not drv.torque_on


def test_when_torque_off_cannot_be_sent_the_driver_still_faults():
    drv, wrap, mock, clock = fault_driver(fail_off=True)
    run(drv, clock, 0.2, cmd=(['gripper'], [0.3]))
    for i in range(1, 7):
        mock.missing.add(i)   # 切断し、OFF も送れない
    with pytest.raises(IoStallError):   # 送れない切断は fault を出して終了（OSError が漏れない）
        for _ in range(6):
            drv.step()
            clock.advance(0.02)
    assert len(wrap.off_calls()) == 1 and not drv.torque_on


def test_io_of_exactly_two_periods_is_not_a_stall_and_sends_no_torque_off():
    drv, wrap, mock, clock = fault_driver(hang_on='read', hang_s=0.04)   # 周期の 2 倍ちょうど
    clock.t = 0.0   # 所要時間の差分が浮動小数点でぶれないよう、0 起点で測る
    drv.step()   # 「超える」ではないので検出しない（境界の仕様を固定する）
    assert drv.io_fault is None and drv.last_io_s == pytest.approx(0.04)
    assert wrap.off_calls() == []
