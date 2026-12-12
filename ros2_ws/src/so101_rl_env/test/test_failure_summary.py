"""失敗分類の自動集計（failure_summary）の単体テスト。"""

import json
import re

import pytest

from so101_rl_env.failure_summary import (
    classify_approach,
    episode_record,
    load_episode_records,
    paired_summary,
    summarize,
)


def _result(index, dist, dxy, dz, events, success=False, stage='grasp',
            steps=100):
    return {
        'index': index, 'success': success, 'failure_stage': stage,
        'steps': steps, 'grasp_events': events,
        'trace': {'dist': dist, 'dist_xy': dxy, 'dz': dz},
    }


def test_classify_approach():
    assert classify_approach(0.07, 0.06, 0.01) == 'reach_shortfall'
    assert classify_approach(0.045, 0.04, 0.01) == 'horizontal_block'
    assert classify_approach(0.045, 0.01, 0.04) == 'descent_block'
    assert classify_approach(0.055, 0.04, 0.04) == 'both_block'
    assert classify_approach(0.028, 0.02, 0.02) == 'marginal_miss'


def test_summarize_counts():
    ok = _result(
        0, [0.05, 0.02], [0.04, 0.01], [0.03, 0.017],
        [{'step': 1, 'attached_after': True}],
        success=True, stage=None, steps=50)
    early = _result(
        1, [0.05, 0.045], [0.04, 0.036], [0.03, 0.027],
        [{'step': 1, 'attached_after': False}])
    records = [episode_record(ok), episode_record(early)]
    s = summarize(records)
    assert s['episodes'] == 2
    assert s['task_success'] == 1
    assert s['failure_stage'] == {'grasp': 1}
    assert s['funnel'] == {
        'reached_0.06m': 2, 'sphere_entered': 1,
        'closed_inside_sphere': 1, 'grasped': 1, 'task_success': 1}
    assert s['close_timing_class'] == {
        'closed_inside': 1, 'closed_outside': 1}
    assert s['grasp_failure_class'] == {'closed_before_entry': 1}
    assert s['min_dist']['within_0.03m'] == 1
    assert s['post_grasp'] == {
        'grasped': 1, 'failed_after_grasp': 0, 'failure_stage': {},
        'conversion_rate': 1.0}
    assert s['approach_class_never_entered'] == {'horizontal_block': 1}


def test_summarize_empty():
    s = summarize([])
    assert s['episodes'] == 0
    assert s['task_success'] == 0
    assert s['min_dist']['median'] is None
    assert s['post_grasp']['conversion_rate'] is None


@pytest.mark.parametrize(('trace', 'trace_error'), [
    (None, 'trace は辞書である必要があります'),
    ({'dist': [0.02], 'dist_xy': [0.0]}, 'trace.dz がありません'),
])
def test_load_episode_records_excludes_invalid_traces(
        tmp_path, trace, trace_error):
    invalid = [
        _result(0, [], [], [], []),
        _result(1, [0.02], [0.0, 0.01], [0.02], []),
        _result(2, [0.02, float('nan')], [0.0, 0.0], [0.02, 0.03], []),
        _result(3, [0.02, 0.03], [0.0, 0.0], [0.02, float('inf')], []),
        _result(4, [0.02], [[0.0]], [0.02], []),
    ]
    ok = _result(
        5, [0.02], [0.0], [0.02],
        [{'step': 0, 'attached_after': True}], success=True, stage=None)
    invalid.append({**ok, 'index': 6, 'trace': trace})
    results = [*invalid[:2], ok, *invalid[2:]]
    path = tmp_path / 'traces.json'
    path.write_text(json.dumps({'results': results}))

    records, anomalies = load_episode_records(path)

    assert records == [episode_record(ok)]
    summary = summarize(records)
    assert summary['episodes'] == summary['task_success'] == 1
    assert len(anomalies) == len(results) - summary['episodes']
    assert [a['index'] for a in anomalies] == [0, 1, 2, 3, 4, 6]
    reasons = ['dist が空', '列長が不一致', 'dist に非有限値',
               'dz に非有限値', 'dist_xy は1次元', trace_error]
    for anomaly, reason, result in zip(anomalies, reasons, invalid):
        assert reason in anomaly['error']
        with pytest.raises(ValueError, match=re.escape(reason)):
            episode_record(result)


def test_load_episode_records_keeps_base_record(tmp_path):
    result = _result(
        0, [0.02], [0.0], [0.02],
        [{'step': 1, 'attached_after': False}])
    path = tmp_path / 'traces.json'
    path.write_text(json.dumps({'results': [result]}))

    records, anomalies = load_episode_records(path)

    assert anomalies == [
        {'index': 0, 'error': 'close_steps の添字が範囲外です: 1'}]
    assert len(records) == 1
    assert records[0]['record'] is None
    summary = summarize(records)
    assert summary['episodes'] == 1
    assert summary['min_dist']['median'] == pytest.approx(0.02)
    assert summary['close_timing_class'] == {}


def test_paired_summary():
    a = _result(
        0, [0.02], [0.0], [0.02],
        [{'step': 0, 'attached_after': True}], success=True, stage=None)
    b = _result(
        0, [0.05], [0.0], [0.05],
        [{'step': 0, 'attached_after': False}])
    p = paired_summary([episode_record(a)], [episode_record(b)])
    assert p['n_pairs'] == 1
    assert p['success_only_first'] == 1
    assert p['success_only_second'] == 0
    assert p['both_closed_n'] == 1
    assert p['first_close_dist']['paired_diff_median'] == (
        pytest.approx(-0.03))
