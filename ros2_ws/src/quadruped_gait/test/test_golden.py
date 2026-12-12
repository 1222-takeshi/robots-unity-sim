"""参照実装（C++）との同一出力の照合。

golden_reference.txt は mini-quadruped の C++ 参照実装
（software/leg_ik.cpp・gait.cpp・posture.cpp）から生成した出力で、
移植（Python）が同じ入力に対して同じ出力になることを見る。
生成の出典と手順はファイル冒頭のコメント参照。許容差 1e-9 は
浮動小数点の最終桁の差を吸収するもので、参照実装の検証テストの
周期許容差（1e-6 deg）より厳しい。
"""
import math
import os

from quadruped_gait.gait import GaitConfig, generate_cycle, generate_foot_positions
from quadruped_gait.posture import ComplementaryFilter, accel_tilt

TOL = 1e-9
GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      'golden_reference.txt')


def _load():
    data = {}
    with open(GOLDEN) as f:
        for line in f:
            if line.startswith('#') or not line.strip():
                continue
            fields = line.split()
            data.setdefault(fields[0], []).append([float(v) for v in fields[1:]])
    return data


def _assert_rows_close(actual, expected_rows, label):
    assert len(actual) == len(expected_rows), label
    for i, (row, expected) in enumerate(zip(actual, expected_rows)):
        assert len(row) == len(expected), f'{label} row {i}'
        for a, e in zip(row, expected):
            assert abs(a - e) <= TOL, f'{label} row {i}: {a!r} vs {e!r}'


def _servo_rows(tag):
    """SERVO 系の行は先頭に行番号を持つため、それを除いた値を返す。"""
    return [row[1:] for row in _load()[tag]]


def test_generate_cycle_matches_reference():
    _assert_rows_close(generate_cycle(GaitConfig()), _servo_rows('SERVO'), 'SERVO')


def test_generate_cycle_backward_matches_reference():
    cfg = GaitConfig()
    cfg.direction = -1.0
    _assert_rows_close(generate_cycle(cfg), _servo_rows('SERVO_BACK'), 'SERVO_BACK')


def test_foot_positions_match_reference():
    data = _load()
    feet = generate_foot_positions(GaitConfig())
    flat = [[i, j, feet[i][j][0], feet[i][j][1]]
            for i in range(len(feet)) for j in range(4)]
    _assert_rows_close(flat, data['FOOT'], 'FOOT')


def test_foot_positions_turn_match_reference():
    cfg = GaitConfig()
    cfg.turn = 0.25
    feet = generate_foot_positions(cfg)
    flat = [[i, j, feet[i][j][0], feet[i][j][1]]
            for i in range(len(feet)) for j in range(4)]
    _assert_rows_close(flat, _load()['FOOT_TURN'], 'FOOT_TURN')


def test_accel_tilt_matches_reference():
    for row in _load()['TILT']:
        ax, ay, az, pitch, roll = row
        t = accel_tilt(ax, ay, az)
        assert abs(t.pitch_deg - pitch) <= TOL
        assert abs(t.roll_deg - roll) <= TOL


def test_filter_sequence_matches_reference():
    f = ComplementaryFilter()
    expected = {int(row[0]): (row[1], row[2]) for row in _load()['FILT']}
    for i in range(200):
        if i < 100:
            f.update(0.0, 0.0, 1.0, 0.0, 0.0, 0.02)
        else:
            f.update(-0.25881904510252074, 0.33036608954967106,
                     0.9076733711903684, 10.0, -5.0, 0.02)
        pitch, roll = expected[i]
        assert abs(f.pitch_deg() - pitch) <= TOL, f'step {i}'
        assert abs(f.roll_deg() - roll) <= TOL, f'step {i}'


def test_golden_file_is_complete():
    data = _load()
    assert len(data['SERVO']) == 40
    assert len(data['SERVO_BACK']) == 40
    assert len(data['FOOT']) == 160
    assert len(data['FOOT_TURN']) == 160
    assert len(data['TILT']) == 5
    assert len(data['FILT']) == 200
    assert math.isfinite(data['SERVO'][0][0])
