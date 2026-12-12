"""ROS を使わず、合成した系列で屋内測位基準の集計を確かめる。"""
import math

import pytest

from eval_localization import (aggregate, classify_f2, evaluate_segment,
                               evaluate_stops, load_intervals_csv,
                               load_series_csv, load_stops_csv, percentile,
                               stats_block)


def series_x(count, step_s=1.0, step_m=1.0):
    """x 方向へ等速で進む真値系列 [(t, x, y, yaw)]。"""
    return [(i * step_s, i * step_m, 0.0, 0.0) for i in range(count)]


def shifted(series, dx, dy, dyaw=0.0):
    return [(t, x + dx, y + dy, yaw + dyaw) for t, x, y, yaw in series]


def run_input(estimate, truth, stops, segments=(), corrections=(), holds=()):
    return dict(estimate=estimate, truth=truth, stops=stops,
                segments=list(segments), corrections=list(corrections),
                holds=list(holds))


def stop(t, goal=None, condition=None):
    return dict(t=t, goal=goal, condition=condition)


def test_percentile_linear_interpolation():
    values = list(range(1, 21))
    assert percentile(values, 95.0) == pytest.approx(19.05)
    assert percentile(values, 50.0) == pytest.approx(10.5)
    assert percentile([0.07], 95.0) == 0.07
    assert percentile([], 95.0) is None


def test_stats_block_empty():
    assert stats_block([], with_p95=True) == dict(
        count=0, mean=None, rms=None, max=None, p95=None)


def test_stop_errors_and_main_pass():
    truth = series_x(11)
    estimate = shifted(truth, 0.03, 0.039, math.radians(2.0))
    stops = [stop(2.0), stop(5.0), stop(9.0)]
    result = aggregate([run_input(estimate, truth, stops)], 'unit', 'F1', 0.05)
    est = result['stops']['estimation_error']
    assert result['stops']['count'] == 3
    assert est['position']['p95'] == pytest.approx(math.hypot(0.03, 0.039))
    assert est['position']['max'] == pytest.approx(math.hypot(0.03, 0.039))
    assert est['yaw']['p95'] == pytest.approx(2.0)
    assert est['position_pass'] is True
    assert est['yaw_pass'] is True
    assert result['main_pass'] is True
    # 副基準の合格線が未決定の間、全体の合否は保留。
    assert result['overall_pass'] is None
    assert result['drift']['threshold'] is None
    assert result['drift']['pass'] is None


def test_main_fail_on_outlier_stop():
    truth = series_x(11)
    estimate = shifted(truth, 0.01, 0.0)
    estimate[9] = (9.0, 9.0 + 0.2, 0.0, 0.0)
    stops = [stop(2.0), stop(5.0), stop(9.0)]
    result = aggregate([run_input(estimate, truth, stops)], 'unit', 'F1', 0.05)
    est = result['stops']['estimation_error']
    assert est['position']['max'] == pytest.approx(0.2)
    assert est['position_pass'] is False
    assert result['main_pass'] is False
    assert result['overall_pass'] is None


def test_arrival_error_with_goal():
    truth = series_x(11)
    estimate = shifted(truth, 0.01, 0.0)
    stops = [stop(5.0, goal=(5.0, 0.03, 0.0)), stop(9.0, goal=(9.0, 0.03, None))]
    result = aggregate([run_input(estimate, truth, stops)], 'unit', 'F1', 0.05)
    arrival = result['stops']['arrival_error']
    assert arrival['position']['max'] == pytest.approx(0.03)
    assert arrival['yaw']['count'] == 1
    assert arrival['yaw']['max'] == pytest.approx(0.0)


def test_unmatched_stop_is_counted_not_used():
    truth = series_x(11)
    estimate = shifted(truth, 0.01, 0.0)
    points, unmatched = evaluate_stops(estimate, truth, [stop(100.0)], 0.05)
    assert points == []
    assert unmatched == 1


def test_trajectory_rms_reproduction_form():
    # 一定オフセットの系列では軌跡全体の RMS がオフセットそのものになる
    # （2 輪 eval_odom の実測再現と同じ計算形の確認）。
    truth = series_x(101, step_m=0.1)
    estimate = shifted(truth, 0.0047, 0.0, 0.0044)
    result = aggregate([run_input(estimate, truth, [stop(50.0)])], 'unit', 'F1', 0.05)
    traj = result['trajectory']
    assert traj['position_error_m']['rms'] == pytest.approx(0.0047)
    assert traj['yaw_error_rms_rad'] == pytest.approx(0.0044)


def test_drift_segment_growth():
    truth = [(float(i), i * 0.1, 0.0, 0.0) for i in range(101)]
    estimate = [(t, x + 0.002 * x, y, yaw) for t, x, y, yaw in truth]
    run = run_input(estimate, truth, [stop(50.0)],
                    segments=[(0.0, 100.0, None)])
    result = aggregate([run], 'unit', 'F1', 0.05)
    segments = result['drift']['segments']
    assert len(segments) == 1
    segment = segments[0]
    assert segment['distance_m'] == pytest.approx(10.0)
    assert segment['error_start_m'] == pytest.approx(0.0)
    assert segment['error_end_m'] == pytest.approx(0.02)
    assert segment['growth_m_per_m'] == pytest.approx(0.002)
    assert result['drift']['growth_m_per_m']['max'] == pytest.approx(0.002)


def test_drift_segment_turns_material():
    # その場旋回を含む区間では旋回量が材料として記録される。
    truth = [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0),
             (2.0, 1.0, 0.0, math.pi), (3.0, 2.0, 0.0, math.pi)]
    matched = [(t, (x + 0.01, y, yaw), (x, y, yaw)) for t, x, y, yaw in truth]
    segment = evaluate_segment(matched, 0.0, 3.0)
    assert segment['turns'] == pytest.approx(0.5)


def test_f2_classification():
    points = [dict(t=t) for t in (5.0, 12.0, 15.0, 25.0)]
    classified = classify_f2(points, [10.0, 20.0])
    after = [p['t'] for p in classified if p['f2_after_correction']]
    before = [p['t'] for p in classified if p['f2_before_correction']]
    assert after == [12.0, 25.0]
    assert before == [5.0, 15.0]


def test_f2_derived_drift_segment():
    truth = [(float(i), i * 0.1, 0.0, 0.0) for i in range(301)]
    estimate = [(t, x + 0.001 * x, y, yaw) for t, x, y, yaw in truth]
    run = run_input(estimate, truth, [stop(150.0)], corrections=[100.0, 200.0])
    result = aggregate([run], 'unit', 'F2', 0.05)
    derived = [s for s in result['drift']['segments']
               if s['source'] == 'f2_correction_interval']
    assert len(derived) == 1
    assert derived[0]['start'] == 100.0
    assert derived[0]['end'] == 200.0
    assert result['stops']['slices'] is not None


def test_hold_is_reference_not_drift():
    truth = [(float(i), 0.0, 0.0, 0.0) for i in range(11)]
    estimate = [(float(i), 0.001 * i, 0.0, 0.0) for i in range(11)]
    run = run_input(estimate, truth, [stop(5.0)], holds=[(0.0, 10.0, None)])
    result = aggregate([run], 'unit', 'F1', 0.05)
    assert result['drift']['segments'] == []
    assert len(result['holds']) == 1
    hold = result['holds'][0]
    assert hold['pos_change_m'] == pytest.approx(0.01)
    assert hold['pos_change_m_per_s'] == pytest.approx(0.001)


def test_condition_slicing():
    truth = series_x(11)
    estimate = shifted(truth, 0.01, 0.0)
    stops = [stop(2.0, condition='bright'), stop(5.0, condition='dark'),
             stop(9.0, condition='bright')]
    result = aggregate([run_input(estimate, truth, stops)], 'unit', 'F3', 0.05)
    by_condition = result['stops']['by_condition']
    assert by_condition['bright']['position']['count'] == 2
    assert by_condition['dark']['position']['count'] == 1


def test_multiple_runs_pool_stops():
    truth = series_x(11)
    estimate = shifted(truth, 0.01, 0.0)
    runs = [run_input(estimate, truth, [stop(2.0), stop(5.0)]),
            run_input(estimate, truth, [stop(1.0), stop(3.0), stop(4.0)])]
    result = aggregate(runs, 'unit', 'F1', 0.05)
    assert result['stops']['count'] == 5
    assert len(result['inputs']) == 2


def test_loaders(tmp_path):
    odom = tmp_path / 'odom.csv'
    odom.write_text('sec,nanosec,x,y,yaw\n10,500000000,1.0,2.0,0.5\n',
                    encoding='utf-8')
    assert load_series_csv(odom) == [(10.5, 1.0, 2.0, 0.5)]

    mock = tmp_path / 'truth.csv'
    mock.write_text('t_mono,t_virt,x,y,yaw_unwrapped,extra\n'
                    '3.0,7.5,1.0,2.0,0.25,9\n', encoding='utf-8')
    assert load_series_csv(mock) == [(7.5, 1.0, 2.0, 0.25)]

    stops = tmp_path / 'stops.csv'
    stops.write_text('t,goal_x,goal_y,goal_yaw,condition\n'
                     '5.0,1.0,2.0,,bright\n7.0,,,,\n', encoding='utf-8')
    loaded = load_stops_csv(stops)
    assert loaded[0] == dict(t=5.0, goal=(1.0, 2.0, None), condition='bright')
    assert loaded[1] == dict(t=7.0, goal=None, condition=None)

    intervals = tmp_path / 'segments.csv'
    intervals.write_text('start,end,condition\n0.0,10.0,dark\n', encoding='utf-8')
    assert load_intervals_csv(intervals, 'start', 'end') == [(0.0, 10.0, 'dark')]
