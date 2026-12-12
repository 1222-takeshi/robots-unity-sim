"""ROS を使わず、合成した記録系列で照合の計算を確かめる。"""
import math
from pathlib import Path

import pytest

from compare_runs import NS_PER_SECOND, Run, aligned_samples, compare_joints, compare_odom, relative_odom
from compare_runs import build_result, summary


def test_identical_series():
    odom = [(10, 4, 2, 0.7), (20, 6, 3, 1.2)]
    result = compare_odom(odom, odom)
    assert result == {
        'samples_compared': 2,
        'interval_s': [0.0, 10 / NS_PER_SECOND],
        'position_deviation_m': dict(mean=0.0, max=0.0, rmse=0.0),
        'final_position_deviation_m': 0.0,
        'final_yaw_deviation_rad': 0.0,
    }


def test_known_offset():
    a = [(10, 0, 0, 0), (20, 1, 0, 0), (30, 2, 0, 0)]
    b = [(100, 0, 0, 0), (110, 1.1, -0.05, 0.03), (120, 2.1, -0.05, 0.03)]
    d = math.hypot(0.1, -0.05)
    result = compare_odom(a, b)
    assert result['position_deviation_m'] == pytest.approx(
        dict(mean=2 * d / 3, max=d, rmse=d * math.sqrt(2 / 3)))
    assert result['final_position_deviation_m'] == pytest.approx(d)
    assert result['final_yaw_deviation_rad'] == pytest.approx(0.03)


def test_initial_pose_rotation():
    relative = relative_odom([(100, 5, 6, math.pi / 2), (110, 4, 8, math.pi)])
    assert relative[0] == (0, (0, 0, 0))
    assert relative[1][0] == 10
    assert relative[1][1] == pytest.approx((2, 1, math.pi / 2))


def test_yaw_unwrap_before_interpolating_and_wrap_final_difference():
    a = [(0, 0, 0, 3.0), (10, 0, 0, 3.0)]
    b = [(100, 0, 0, 3.0), (120, 0, 0, -3.0)]
    assert compare_odom(a, b)['final_yaw_deviation_rad'] == pytest.approx(math.pi - 3)
    turning = [(0, 0, 0, 0), (5, 0, 0, 2), (10, 0, 0, -2)]
    assert compare_odom(a, turning)['final_yaw_deviation_rad'] == pytest.approx(-2)


def test_exclude_outside_samples():
    a = [(0, (0,)), (10, (10,)), (20, (20,)), (30, (30,))]
    b = [(5, (10,)), (25, (50,))]
    assert list(aligned_samples(a, b)) == [(10, (10,), (20,)), (20, (20,), (40,))]
    odom_a = [(t * NS_PER_SECOND, 0, 0, 0) for t in (0, 1, 2, 3)]
    odom_b = [(t * NS_PER_SECOND, 0, 0, 0) for t in (4, 6)]
    result = compare_odom(odom_a, odom_b)
    assert result['samples_compared'] == 3
    assert result['interval_s'] == [0, 2]


def test_joint_interpolation_uses_odom_time_and_relative_positions():
    a = Run('a', Path('a'), Path('a/bag'), [(10, 0, 0, 0)],
            {'wheel': [(11, 10), (13, 11), (15, 12)], 'a_only': [(11, 0)]})
    b = Run('b', Path('b'), Path('b/bag'), [(100, 0, 0, 0)],
            {'wheel': [(101, 20), (105, 24)]})
    assert compare_joints(a, b) == {
        'wheel': pytest.approx(dict(mean=1, max=2, rmse=math.sqrt(5 / 3)))
    }


def test_duplicate_stamps_keep_record_order():
    a = [(0, (0,)), (0, (1,)), (10, (2,))]
    b = [(0, (0,)), (0, (3,)), (10, (4,))]
    assert list(aligned_samples(a, b)) == [
        (0, (0,), (0,)), (0, (1,), (3,)), (10, (2,), (4,)),
    ]


def test_stamp_axis_advances_with_duplicates():
    a = Run('a', Path('a'), Path('a/bag'),
            [(10, 0, 0, 0), (10, 1, 0, 0), (11, 2, 0, 0)],
            {'wheel': [(10, 0), (11, 1)]})
    b = Run('b', Path('b'), Path('b/bag'), [(100, 0, 0, 0), (102, 1, 0, 0)],
            {'wheel': [(100, 0), (102, 1)]})

    result = build_result(a, b)
    assert result['stamp_axis'] == {
        'a': {'samples': 3, 'distinct_stamps': 2, 'span_s': 1 / NS_PER_SECOND},
        'b': {'samples': 2, 'distinct_stamps': 2, 'span_s': 2 / NS_PER_SECOND},
        'comparable': True,
    }
    assert result['odom'] == compare_odom(a.odom, b.odom)
    assert result['joint_states'] == compare_joints(a, b)


def test_constant_stamp_skips_comparison():
    a = Run('a', Path('a'), Path('a/bag'), [(10, 0, 0, 0), (11, 1, 0, 0)],
            {'wheel': [(10, 0)]})
    b = Run('b', Path('b'), Path('b/bag'), [(100, 0, 0, 0), (100, 1, 0, 0)],
            {'wheel': [(100, 0)]})

    result = build_result(a, b)
    assert result['stamp_axis']['comparable'] is False
    assert result['stamp_axis']['b'] == {'samples': 2, 'distinct_stamps': 1, 'span_s': 0.0}
    assert result['odom'] is None
    assert result['joint_states'] == {}


def test_single_odom_sample_is_not_comparable():
    a = Run('a', Path('a'), Path('a/bag'), [(10, 0, 0, 0)], {})
    b = Run('b', Path('b'), Path('b/bag'), [(100, 0, 0, 0), (101, 1, 0, 0)], {})

    assert build_result(a, b)['stamp_axis']['comparable'] is False


def test_summary_identifies_single_stamp_run():
    a = Run('a', Path('a'), Path('a/bag'), [(10, 0, 0, 0), (11, 1, 0, 0)], {})
    b = Run('b', Path('b'), Path('b/bag'), [(100, 0, 0, 0), (100, 1, 0, 0)], {})

    report = summary(build_result(a, b))
    assert '## stamp 基準の照合不可' in report
    assert '再生記録 **b** は単一 stamp（/odom 2 件、相異なる stamp 数 1、span 0.0 s）' in report
    assert '比較サンプル数' not in report


def test_truth_identical_absolute_series():
    truth_a = [(10, 5, 5, 0.0), (20, 6, 5, 0.0), (30, 7, 5, 0.0)]
    truth_b = [(100, 5, 5, 0.0), (110, 6, 5, 0.0), (120, 7, 5, 0.0)]
    a = Run('a', Path('a'), Path('a/bag'), [(10, 0, 0, 0), (30, 2, 0, 0)], {}, truth_a)
    b = Run('b', Path('b'), Path('b/bag'), [(100, 0, 0, 0), (120, 2, 0, 0)], {}, truth_b)
    result = build_result(a, b)['truth']
    assert result['available'] is True
    assert result['comparable'] is True
    assert result['samples_compared'] == 3
    assert result['position_deviation_m'] == dict(mean=0.0, max=0.0, rmse=0.0)
    assert result['final_position_deviation_m'] == 0.0
    assert result['final_yaw_deviation_rad'] == 0.0


def test_truth_absolute_offset_is_not_normalized():
    # 原点正規化をすると消えてしまう絶対位置のずれが、そのまま読み値に出ること。
    a = Run('a', Path('a'), Path('a/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {},
            [(0, 5, 5, 0.0), (10, 6, 5, 0.0)])
    b = Run('b', Path('b'), Path('b/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {},
            [(50, 5.5, 5, 0.0), (60, 6.5, 5, 0.0)])
    result = build_result(a, b)['truth']
    assert result['position_deviation_m'] == pytest.approx(dict(mean=0.5, max=0.5, rmse=0.5))
    assert result['final_position_deviation_m'] == pytest.approx(0.5)


def test_truth_missing_keeps_existing_comparison():
    a = Run('a', Path('a'), Path('a/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {},
            [(0, 0, 0, 0.0), (10, 1, 0, 0.0)])
    b = Run('b', Path('b'), Path('b/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {})
    result = build_result(a, b)
    assert result['truth']['available'] is False
    assert 'b' in result['truth']['reason']
    assert result['odom'] is not None
    assert result['truth']['odom_vs_truth']['a'] is not None
    assert result['truth']['odom_vs_truth']['b'] is None
    assert '真値照合なし' in summary(result)


def test_truth_degenerate_stamp_axis():
    a = Run('a', Path('a'), Path('a/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {},
            [(0, 0, 0, 0.0), (10, 1, 0, 0.0)])
    b = Run('b', Path('b'), Path('b/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {},
            [(50, 0, 0, 0.0), (50, 1, 0, 0.0)])
    result = build_result(a, b)
    assert result['stamp_axis']['comparable'] is True
    assert result['truth']['available'] is True
    assert result['truth']['comparable'] is False
    assert '真値の照合不可' in summary(result)


def test_odom_vs_truth_known_drift():
    a = Run('a', Path('a'), Path('a/bag'),
            [(0, 0, 0, 0), (10, 1, 0.3, 0)], {},
            [(0, 0, 0, 0.0), (10, 1, 0, 0.0)])
    b = Run('b', Path('b'), Path('b/bag'),
            [(0, 0, 0, 0), (10, 1, 0, 0)], {},
            [(0, 0, 0, 0.0), (10, 1, 0, 0.0)])
    result = build_result(a, b)['truth']
    stats = result['odom_vs_truth']['a']
    assert stats['samples_compared'] == 2
    assert stats['position_deviation_m'] == pytest.approx(
        dict(mean=0.15, max=0.3, rmse=0.3 * math.sqrt(0.5)))
    assert stats['final_position_deviation_m'] == pytest.approx(0.3)
    assert result['odom_vs_truth']['b']['final_position_deviation_m'] == 0.0


def test_summary_includes_truth_section():
    truth = [(0, 0, 0, 0.0), (10, 1, 0, 0.0)]
    a = Run('a', Path('a'), Path('a/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {}, truth)
    b = Run('b', Path('b'), Path('b/bag'), [(0, 0, 0, 0), (10, 1, 0, 0)], {}, truth)
    report = summary(build_result(a, b))
    assert '## 真値照合' in report
    assert '終端位置ずれ [m] 0.0' in report
