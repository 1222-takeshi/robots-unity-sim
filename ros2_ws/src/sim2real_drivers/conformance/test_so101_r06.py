"""R-06: 実機の安全（driver 内蔵）。ドライバ部品（ArmDriver）に fake clock と mock バスをつないだ試験。

(a) 遷移 (b) limit (c) 鮮度 (e) 不正値。(d) の I/O、(a)(b)(f) のうち起動を伴う項目は test_so101_r06_node.py（プロセス単位）。
"""
import math

import pytest

from helpers import IDS, FakeClock, RAD_PER_TICK, mock_bus, template_joints
from so101_hardware import protocol
from so101_hardware.driver import ArmDriver

NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']


def make(**kw):
    clock = FakeClock()
    bus, mock, _ = mock_bus(clock, tau_s=0.05)
    joints, _ = template_joints()
    d = ArmDriver(bus, joints, clock=clock, nominal_dt_s=0.02, **kw)
    d.start()
    return d, mock, clock


def goal_writes(mock):
    out = []
    for p in mock.sent:
        try:
            _, inst, params = protocol.parse_instruction(p)
        except protocol.ProtocolError:
            continue
        if inst == protocol.INST_SYNC_WRITE and params[0] == protocol.REG_ACC:
            body = params[2:]
            out.append({body[k]: protocol.from_u16(body[k + 2:k + 4]) for k in range(0, len(body), 8)})
    return out


def run(d, clock, seconds, target=None, period=0.02):
    for _ in range(int(round(seconds / period))):
        if target is not None:
            d.command(NAMES, target)
        clock.advance(period)
        d.step()


# --- (a) 遷移 ----------------------------------------------------------------------------------------
def test_r06a_starts_with_torque_off_and_waits():
    d, mock, clock = make()
    run(d, clock, 1.0)
    assert all(mock.torque(i) == 0 for i in IDS)


def test_r06a_first_valid_command_writes_current_position_before_torque_on():
    d, mock, clock = make()
    run(d, clock, 0.2)
    n_before = len(mock.sent)
    run(d, clock, 0.02, [0.3] * 6)
    first = next(w for w in goal_writes(type('M', (), {'sent': mock.sent[n_before:]})))
    assert all(abs(first[i] - 2048) * RAD_PER_TICK <= math.radians(0.1) + 1e-9 for i in IDS), first
    assert all(mock.torque(i) == 1 for i in IDS)


# --- (b) limit --------------------------------------------------------------------------------------
def test_r06b_out_of_range_command_is_clamped_and_speed_is_limited():
    d, mock, clock = make(max_velocity_rad_s=2.0)
    joints, _ = template_joints()
    run(d, clock, 0.1, [0.0] * 6)
    over = [j.max_rad + 0.2 for j in joints]
    prev = {i: 2048 for i in IDS}
    for _ in range(100):
        d.command(NAMES, over)
        clock.advance(0.02)
        d.step()
        cur = goal_writes(mock)[-1]
        for j in joints:
            # 範囲内。ticks への丸めで 1 カウント(約 0.088°)までは超えうる（R-02 も量子化 1 カウントを許容している）
            assert j.min_rad - RAD_PER_TICK <= j.to_rad(cur[j.servo_id]) <= j.max_rad + RAD_PER_TICK
            assert abs(cur[j.servo_id] - prev[j.servo_id]) * RAD_PER_TICK <= 2.0 * 0.02 + RAD_PER_TICK
        prev = cur


# --- (c) 鮮度 ---------------------------------------------------------------------------------------
def test_r06c_same_value_command_keeps_running_without_hold():
    d, mock, clock = make(command_timeout_s=0.5)
    run(d, clock, 3.0, [0.2] * 6)
    assert not d.holding


def test_r06c_publisher_stop_holds_current_position_within_deadline_plus_one_period():
    d, mock, clock = make(command_timeout_s=0.5)
    run(d, clock, 1.0, [0.5] * 6)
    run(d, clock, 0.5 + 0.02 + 0.001)         # 期限 0.5 s + 1 周期
    assert d.holding
    here = {n: p for n, (p, _) in d.measured.items()}
    assert all(abs(d.target[n] - here[n]) < 1e-9 for n in NAMES)   # 目標 = 現在位置（保持）


# --- (e) 不正値 -------------------------------------------------------------------------------------
def test_r06e_nan_inf_and_unknown_names_are_dropped_without_refreshing_deadline():
    d, mock, clock = make(command_timeout_s=0.5)
    run(d, clock, 0.5, [0.2] * 6)
    t_last, tgt = d.last_cmd_t, dict(d.target)
    for _ in range(40):                          # 無効な値だけが来続ける
        d.command(['shoulder_pan', 'nope', 'gripper'], [float('nan'), 1.0, float('inf')])
        clock.advance(0.02)
        d.step()
    assert d.last_cmd_t == t_last
    assert d.holding                              # 有効な指令が途切れた扱いになる
