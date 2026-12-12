"""ROS を使わず、既存ハーネスの記録形式の合成フィクスチャで確かめる。"""
import csv
import json

import pytest

from eval_localization import aggregate
from prepare_scenario_inputs import (lap_intervals, load_arrival_truth,
                                     map_pose_rows, t1_stops,
                                     t2_stops_segments)


def trial(index, end, goal=(1.2, 1.2, 0.0), **extra):
    base = dict(index=index,
                goal=dict(name=f'G{index}', x=goal[0], y=goal[1], yaw=goal[2]),
                valid=True,
                timing=dict(end_stamp_s=end))
    base.update(extra)
    return base


def test_t1_stops_from_scored_trials():
    payload = dict(trials=[trial(1, 100.0), trial(2, 130.0, (-1.2, 1.0, 1.5))])
    stops, skipped = t1_stops(payload, {})
    assert [s['t'] for s in stops] == [100.0, 130.0]
    assert stops[0]['goal'] == (1.2, 1.2, 0.0)
    assert stops[1]['goal'] == (-1.2, 1.0, 1.5)
    assert skipped == dict(constraint=0, invalid=0, no_timing=0)


def test_t1_skips_constraint_and_invalid():
    payload = dict(trials=[
        trial(1, 100.0),
        trial(2, 200.0, constraint=True),
        trial(3, 300.0, valid=False),
    ])
    stops, skipped = t1_stops(payload, {})
    assert [s['t'] for s in stops] == [100.0]
    assert skipped == dict(constraint=1, invalid=1, no_timing=0)


def test_t1_end_stamp_fallback_to_sidecar():
    no_timing = trial(1, None)
    no_timing['timing'] = None
    stops, skipped = t1_stops(dict(trials=[no_timing]), {1: 555.5})
    assert [s['t'] for s in stops] == [555.5]
    assert skipped['no_timing'] == 0
    stops, skipped = t1_stops(dict(trials=[no_timing]), {})
    assert stops == []
    assert skipped['no_timing'] == 1


def test_t1_missing_constraint_key_is_scored():
    # 旧形式の結果 JSON（constraint キーなし）も採点対象として扱う。
    legacy = trial(1, 100.0)
    assert 'constraint' not in legacy or not legacy['constraint']
    stops, _ = t1_stops(dict(trials=[legacy]), {})
    assert len(stops) == 1


def test_load_arrival_truth(tmp_path):
    path = tmp_path / 'arrival_truth.csv'
    path.write_text(
        'trial,sec,nanosec,x,y,yaw\n'
        '1,10,500000000,0.1,0.2,0.3\n'
        '1,11,0,0.4,0.5,0.6\n'
        '2,20,0,1.0,1.0,0.0\n', encoding='utf-8')
    last_stamp, rows = load_arrival_truth(path)
    assert last_stamp == {1: 11.0, 2: 20.0}
    assert rows[0] == ['10', '500000000', '0.1', '0.2', '0.3']
    assert len(rows) == 3


def phases_fixture(with_lap_keys=True):
    phases = dict(
        run_start=10.0, run_end=110.0,
        segments=[
            dict(index=0, segment=['spin'], end=20.0),
            dict(index=1, segment=['goto', 1.2, 0.0], end=30.0),
            dict(index=2, segment=['goto', 0.0, 0.0], end=45.0),
            dict(index=3, segment=['spin'], end=55.0),
            dict(index=4, segment=['goto', 1.2, 0.0], end=65.0),
            dict(index=5, segment=['goto', 0.0, 0.0], end=80.0),
            dict(index=6, segment=['align', 0.0], end=110.0),
        ])
    if with_lap_keys:
        phases['lap1_start'] = 10.0
        phases['lap2_start'] = 45.0
    return phases


def test_t2_stops_and_segments():
    stops, segments = t2_stops_segments(phases_fixture())
    assert [s['t'] for s in stops] == [30.0, 45.0, 65.0, 80.0, 110.0]
    assert stops[0]['goal'] == (1.2, 0.0, None)
    assert stops[-1]['goal'] == (0.0, 0.0, 0.0)
    assert segments == [(10.0, 45.0), (45.0, 110.0)]


def test_t2_lap_intervals_fallback_without_keys():
    phases = phases_fixture(with_lap_keys=False)
    assert lap_intervals(phases) == [(10.0, 45.0), (45.0, 110.0)]


def test_map_pose_rows(tmp_path):
    path = tmp_path / 'map_pose.csv'
    path.write_text(
        'sec,nanosec,opt_x,opt_y,opt_yaw,corr_x,corr_y,corr_yaw\n'
        '10,500000000,1.0,2.0,0.5,0.1,0.1,0.1\n', encoding='utf-8')
    assert map_pose_rows(path) == [['10', '500000000', '1.0', '2.0', '0.5']]


def test_end_to_end_t2_aggregation_format():
    # T2 の停止点・区間を合成系列にかけて、集計が基準の形式で出る
    # ことを確かめる（主基準の判定と副基準の測定値の併記、全体の
    # 合否は保留）。
    stops, segments = t2_stops_segments(phases_fixture())
    # 真値系列は停止点の目標を順に通るものにする（区間の距離も
    # 取れるように）。
    anchors = [(0.0, 0.0, 0.0)] + [
        (s['t'], s['goal'][0], s['goal'][1]) for s in stops]
    truth = []
    for i in range(121):
        t = float(i)
        for (t0, x0, y0), (t1, x1, y1) in zip(anchors, anchors[1:]):
            if t0 <= t <= t1:
                r = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                truth.append((t, x0 + (x1 - x0) * r, y0 + (y1 - y0) * r, 0.0))
                break
        else:
            truth.append((t, anchors[-1][1], anchors[-1][2], 0.0))
    estimate = [(t, x + 0.01, y, yaw) for t, x, y, yaw in truth]
    stop_defs = [dict(t=s['t'], goal=s['goal'], condition=None) for s in stops]
    run = dict(estimate=estimate, truth=truth, stops=stop_defs,
               segments=[(a, b, None) for a, b in segments],
               corrections=[], holds=[])
    result = aggregate([run], 'unit', 'F0', 0.05)
    assert result['stops']['count'] == 5
    assert result['main_pass'] is True
    assert len(result['drift']['segments']) == 2
    assert result['overall_pass'] is None
    assert '保留' in result['overall_status']


def test_written_csv_shapes(tmp_path):
    # 書き出した CSV が eval_localization のローダで読める形である
    # こと（t1/t2 の出力形式の固定）。
    from eval_localization import load_intervals_csv, load_stops_csv
    from prepare_scenario_inputs import write_segments_csv, write_stops_csv

    stops_path = tmp_path / 'stops.csv'
    write_stops_csv(stops_path, [dict(t=30.0, goal=(1.2, 0.0, None),
                                      condition=None)])
    loaded = load_stops_csv(stops_path)
    assert loaded == [dict(t=30.0, goal=(1.2, 0.0, None), condition=None)]

    segments_path = tmp_path / 'segments.csv'
    write_segments_csv(segments_path, [(10.0, 45.0)])
    assert load_intervals_csv(segments_path, 'start', 'end') == [
        (10.0, 45.0, None)]

    with open(stops_path, encoding='utf-8') as f:
        assert next(csv.reader(f)) == ['t', 'goal_x', 'goal_y',
                                       'goal_yaw', 'condition']
    payload = json.dumps(dict(trials=[]))
    assert json.loads(payload) == dict(trials=[])
