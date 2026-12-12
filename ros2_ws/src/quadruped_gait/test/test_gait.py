"""歩容生成の検証。mini-quadruped の参照実装の検証テスト
（software/tests/test_main.cpp の [1]〜[6]）の流用。
許容差は参照実装の数値チェックのまま（足先ステップ <= 8 mm、
サーボステップ <= 12 deg、周期 1e-6 deg）。
"""
import math

from quadruped_gait.gait import (GaitConfig, Leg, generate_cycle,
                                 generate_foot_positions, leg_joint_angles,
                                 leg_name, to_servo_angles)

FOOT_STEP_MAX_MM = 8.0
SERVO_STEP_MAX_DEG = 12.0
SERVO_MIN_DEG = 0.0
SERVO_MAX_DEG = 180.0
PERIOD_TOL_DEG = 1e-6


def test_foot_trajectory_continuity():
    cfg = GaitConfig()
    feet = generate_foot_positions(cfg)
    steps = cfg.steps_per_cycle
    for j in range(4):
        m = 0.0
        for i in range(steps):
            cur = feet[i][j]
            nxt = feet[(i + 1) % steps][j]
            m = max(m, math.hypot(nxt[0] - cur[0], nxt[1] - cur[1]))
        assert m <= FOOT_STEP_MAX_MM, f'{leg_name(Leg(j))}: max {m:.2f} mm'


def test_servo_angle_continuity():
    cfg = GaitConfig()
    servo = generate_cycle(cfg)
    steps = cfg.steps_per_cycle
    for c in range(8):
        m = 0.0
        for i in range(steps):
            m = max(m, abs(servo[(i + 1) % steps][c] - servo[i][c]))
        assert m <= SERVO_STEP_MAX_DEG, f'column {c}: max {m:.2f} deg'


def test_servo_angle_range():
    cfg = GaitConfig()
    servo = generate_cycle(cfg)
    for c in range(8):
        values = [row[c] for row in servo]
        assert SERVO_MIN_DEG <= min(values) and max(values) <= SERVO_MAX_DEG, \
            f'column {c}: {min(values):.1f} .. {max(values):.1f}'


def test_periodicity():
    cfg = GaitConfig()
    servo = generate_cycle(cfg)
    max_err = 0.0
    for j in range(4):
        leg = Leg(j)
        a1, a2 = leg_joint_angles(1.0 + cfg.phase_offset[j], cfg)
        hip, knee = to_servo_angles(leg, a1, a2, cfg)
        max_err = max(max_err, abs(hip - servo[0][2 * j]),
                      abs(knee - servo[0][2 * j + 1]))
    assert max_err <= PERIOD_TOL_DEG


def test_diagonal_pair_consistency():
    cfg = GaitConfig()
    servo = generate_cycle(cfg)
    max_err = 0.0
    for row in servo:
        max_err = max(max_err, abs(row[0] - row[6]), abs(row[1] - row[7]))
    assert max_err <= 1e-9


def test_turning_stride_scaling():
    cfg = GaitConfig()
    cfg.turn = 0.25
    feet = generate_foot_positions(cfg)
    for j in range(4):
        xs = [feet[i][j][0] for i in range(cfg.steps_per_cycle)]
        travel = max(xs) - min(xs)
        left = j in (0, 2)  # FL, RL
        expect = cfg.stride * (0.75 if left else 1.25)
        assert abs(travel - expect) <= 0.6, \
            f'{leg_name(Leg(j))} travel {travel:.2f} mm (expect {expect:.2f})'


def test_turning_servo_range():
    for t in (-0.3, 0.3):
        cfg = GaitConfig()
        cfg.turn = t
        for row in generate_cycle(cfg):
            for v in row:
                assert 0.0 <= v <= 180.0
