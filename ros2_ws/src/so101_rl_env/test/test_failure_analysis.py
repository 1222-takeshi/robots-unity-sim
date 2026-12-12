"""評価ファネルと掴み失敗の排他分類（failure_analysis）の単体テスト。"""

import hashlib
import json

import pytest

from so101_rl_env.failure_analysis import (
    band_of,
    build_analysis,
    close_behavior_stats,
    closest_distance_stats,
    closest_offset_stats,
    compare_rounds,
    distance_over_time_stats,
    episode_record,
    funnel,
    load_floor_criteria,
    main,
    render_markdown,
    render_next_round_skeleton,
    summarize,
    summarize_with_tasks,
)


def _episode(dists, events=(), success=False):
    return {
        'trace': {
            'dist': dists,
            'dist_xy': [0.0] * len(dists),
            'dz': [0.0] * len(dists),
        },
        'grasp_events': [
            {'dist': dist, 'attached_after': attached}
            for dist, attached in events
        ],
        'success': success,
    }


@pytest.mark.parametrize(('dists', 'events', 'failure'), [
    ([0.08, 0.07], [], 'reach_not_met'),
    ([0.08, 0.06], [], 'sphere_not_entered'),
    ([0.08, 0.03], [(0.031, False)], 'no_close_inside'),
    ([0.08, 0.03], [(0.03, False)], 'closed_without_attachment'),
])
def test_grasp_failure_types(dists, events, failure):
    assert episode_record(_episode(dists, events))['grasp_failure_type'] == failure


@pytest.mark.parametrize(('dist', 'enters'), [(0.06, False), (0.03, True)])
def test_trace_distance_boundaries(dist, enters):
    stages = funnel(_episode([0.08, dist, 0.07]))
    assert stages['reach_0.06'] is True
    assert stages['enter_0.03'] is enters


def test_close_distance_boundary():
    assert funnel(_episode([0.02], [(0.03, False)]))['close_inside'] is True


@pytest.mark.parametrize('success', [False, True])
def test_attachment_on_later_close(success):
    episode = _episode([0.02], [(0.03, False), (0.02, True)], success=success)
    record = episode_record(episode)
    assert record['funnel']['grasp_established'] is True
    assert record['funnel']['success'] is success
    assert record['grasp_failure_type'] is None


def test_funnel_with_empty_trace():
    assert funnel(_episode([], [(0.02, True)], success=True)) == {
        'reach_0.06': False,
        'enter_0.03': False,
        'close_inside': True,
        'grasp_established': True,
        'success': True,
    }


def test_summarize_counts():
    episodes = [
        _episode([0.07]),
        _episode([0.06]),
        _episode([0.03], [(0.04, False)]),
        _episode([0.03], [(0.03, False)]),
        _episode([0.03], [(0.03, True)]),
        _episode([0.03], [(0.03, True)], success=True),
    ]
    assert summarize(episodes) == {
        'funnel': {
            'reach_0.06': 5, 'enter_0.03': 4, 'close_inside': 3,
            'grasp_established': 2, 'success': 1,
        },
        'grasp_failure_types': {
            'reach_not_met': 1, 'sphere_not_entered': 1,
            'no_close_inside': 1, 'closed_without_attachment': 1,
        },
    }


def test_summarize_empty():
    assert summarize([]) == {
        'funnel': {
            'reach_0.06': 0, 'enter_0.03': 0, 'close_inside': 0,
            'grasp_established': 0, 'success': 0,
        },
        'grasp_failure_types': {
            'reach_not_met': 0, 'sphere_not_entered': 0,
            'no_close_inside': 0, 'closed_without_attachment': 0,
        },
    }


@pytest.mark.parametrize(('pos', 'expected'), [
    ((0.249, 0, 0), ('near_lt_0.25', 'front_lt_90')),
    ((0.25, 0, 0), ('mid_0.25_0.32', 'front_lt_90')),
    ((0.32, 0, 0), ('far_ge_0.32', 'front_lt_90')),
    ((0, 0.25, 0), ('mid_0.25_0.32', 'rear_ge_90')),
    ((0, -0.25, 0), ('mid_0.25_0.32', 'rear_ge_90')),
])
def test_band_of_boundaries(pos, expected):
    assert band_of(pos) == expected


@pytest.fixture
def evaluation_rows():
    tasks = [
        dict(color='blue', zone_color='yellow', template_id=1, block_pos=[0.25, 0, 0]),
        dict(color='red', zone_color='green', template_id=2, block_pos=[0, 0.32, 0]),
        dict(color='blue', zone_color='yellow', template_id=1, block_pos=[0.20, 0, 0]),
    ]
    episodes = [
        dict(_episode([0.02], [(0.02, True)], success=True),
             index=0, color='blue', template_id=1),
        dict(_episode([0.07]), index=1, color='red', template_id=2,
             failure_stage='reach'),
        dict(_episode([0.03]), index=2, color='blue', template_id=1,
             failure_stage='grasp'),
    ]
    return episodes, tasks


def test_summarize_with_tasks(evaluation_rows):
    episodes, tasks = evaluation_rows
    layers = {
        'L1': [dict(tasks[0], block_pos=[0.2500000001, 0, 0]), tasks[2]],
        'L2': [tasks[1]],
        'L3': [],
    }
    result = summarize_with_tasks(reversed(episodes), tasks, layers)

    assert result['by_layer'] == {
        'L1': summarize([episodes[0], episodes[2]]),
        'L2': summarize([episodes[1]]),
        'L3': summarize([]),
    }
    assert result['by_combo'] == {
        'blue->yellow': {'n': 2, 'successes': 1, 'failure_breakdown': {'grasp': 1}},
        'red->green': {'n': 1, 'successes': 0, 'failure_breakdown': {'reach': 1}},
    }
    assert result['by_band'] == {
        'near_lt_0.25': {'n': 1, 'successes': 0},
        'mid_0.25_0.32': {'n': 1, 'successes': 1},
        'far_ge_0.32': {'n': 1, 'successes': 0},
        'front_lt_90': {'n': 2, 'successes': 1},
        'rear_ge_90': {'n': 1, 'successes': 0},
    }
    assert 'combo_floors' not in result
    assert 'all_floors_met' not in result


def test_summarize_with_unmatched_layer(evaluation_rows):
    episodes, tasks = evaluation_rows
    with pytest.raises(ValueError, match='task index 2: no matching layer'):
        summarize_with_tasks(episodes, tasks, {'L1': tasks[:2]})


@pytest.mark.parametrize(('field', 'value'), [('color', 'green'), ('template_id', 99)])
def test_summarize_with_mismatched_task(evaluation_rows, field, value):
    episodes, tasks = evaluation_rows
    tasks[1][field] = value
    with pytest.raises(ValueError, match=f'task index 1: {field} mismatch'):
        summarize_with_tasks(episodes, tasks)


@pytest.mark.parametrize('result_zone', ['missing', 'green', 'yellow', None])
def test_summarize_with_optional_result_zone_color(evaluation_rows, result_zone):
    episodes, tasks = evaluation_rows
    if result_zone != 'missing':
        episodes[1]['zone_color'] = result_zone
    if result_zone in ('missing', 'green'):
        assert summarize_with_tasks(episodes, tasks)['by_combo']['red->green']['n'] == 1
    else:
        with pytest.raises(ValueError, match='task index 1: zone_color mismatch') as exc:
            summarize_with_tasks(episodes, tasks)
        assert str(exc.value) == (
            f"task index 1: zone_color mismatch ({result_zone!r} != 'green')")


def test_summarize_with_mismatched_lengths(evaluation_rows):
    episodes, tasks = evaluation_rows
    with pytest.raises(ValueError, match='same length'):
        summarize_with_tasks(episodes, tasks[:-1])


def test_summarize_with_invalid_index(evaluation_rows):
    episodes, tasks = evaluation_rows
    episodes[1]['index'] = 0
    with pytest.raises(ValueError, match='expected episode index 1'):
        summarize_with_tasks(episodes, tasks)


def test_summarize_with_floor_criteria(evaluation_rows, tmp_path):
    episodes, tasks = evaluation_rows
    path = tmp_path / 'floor_criteria.json'
    path.write_text('{"default_min": 2, "overrides": {"blue->yellow": 1}}', encoding='utf-8')
    criteria = load_floor_criteria(path)
    result = summarize_with_tasks(episodes, tasks, floor_criteria=criteria)
    assert result['combo_floors'] == {
        'blue->yellow': {'n': 2, 'successes': 1, 'floor': 1, 'met': True},
        'red->green': {'n': 1, 'successes': 0, 'floor': 2, 'met': False},
    }
    assert result['all_floors_met'] is False
    result = summarize_with_tasks(episodes[:1], tasks[:1], floor_criteria=criteria)
    assert result['all_floors_met'] is True


def test_floor_criteria_requires_default_min(tmp_path):
    path = tmp_path / 'floor_criteria.json'
    path.write_text('{"overrides": {"blue->yellow": 1}}', encoding='utf-8')
    with pytest.raises(ValueError, match='default_min'):
        load_floor_criteria(path)
    with pytest.raises(ValueError, match='default_min'):
        summarize_with_tasks([], [], floor_criteria={})


def test_a3_statistics_for_short_traces():
    success = _episode([0.09, 0.01, 0.03], [(0.02, True)], success=True)
    horizontal = _episode([0.12, 0.04], [(0.06, False), (0.04, False)])
    descent = _episode([0.05], [(0.08, False)])
    attached_failure = _episode([0.02], [(0.03, True)])
    success['trace'].update(dist_xy=[0.09, 0.01, 0.03], dz=[0.0, 0.0, 0.0])
    horizontal['trace'].update(dist_xy=[0.12, 0.04], dz=[0.0, 0.01])
    descent['trace'].update(dist_xy=[0.02], dz=[-0.04])
    horizontal.update(steps=1500, gate_suppressed_steps=8)
    descent.update(steps=1499, gate_suppressed_steps=4)
    attached_failure.update(steps=1500)
    episodes = [success, horizontal, descent, attached_failure]

    distances = closest_distance_stats(iter(episodes))
    assert distances['all'] == pytest.approx({'median': 0.03, 'q1': 0.0175, 'q3': 0.0425})
    assert distances['success'] == {'median': 0.01, 'q1': 0.01, 'q3': 0.01}
    assert distances['grasp_failure'] == pytest.approx(
        {'median': 0.045, 'q1': 0.0425, 'q3': 0.0475})
    assert closest_offset_stats(iter(episodes)) == {
        'dist_xy_median': 0.015,
        'dz_median': 0.0,
        'approach_breakdown': {
            'reach_shortfall': 0, 'horizontal_block': 1, 'descent_block': 1,
            'both_block': 0, 'marginal_miss': 0,
        },
    }
    time = distance_over_time_stats(iter(episodes))
    assert time['success'] == pytest.approx({'early_mean_median': 0.09, 'late_mean_median': 0.02})
    assert time['grasp_failure'] == pytest.approx(
        {'early_mean_median': 0.085, 'late_mean_median': 0.045})
    assert time['timeouts'] == 2
    assert close_behavior_stats(iter(episodes)) == {
        'close_count_median': {'success': 1, 'grasp_failure': 1.5},
        'first_close_dist_median': 0.045,
        'gate_suppressed_steps': 12,
    }


def test_distance_over_time_uses_first_and_last_200_steps():
    episode = _episode([0.08] * 200 + [0.7] * 13 + [0.04] * 200)
    assert distance_over_time_stats([episode]) == {
        'success': None,
        'grasp_failure': {'early_mean_median': 0.08, 'late_mean_median': 0.04},
        'timeouts': 0,
    }


@pytest.mark.parametrize('episodes', [[], [_episode([])]])
def test_a3_statistics_without_distance_or_close_samples(episodes):
    assert closest_distance_stats(episodes) == dict.fromkeys(('all', 'success', 'grasp_failure'))
    offsets = closest_offset_stats(episodes)
    assert offsets['dist_xy_median'] is None
    assert offsets['dz_median'] is None
    assert set(offsets['approach_breakdown'].values()) == {0}
    assert distance_over_time_stats(episodes) == {
        'success': None, 'grasp_failure': None, 'timeouts': 0,
    }
    assert close_behavior_stats(episodes) == {
        'close_count_median': {'success': None, 'grasp_failure': 0 if episodes else None},
        'first_close_dist_median': None,
        'gate_suppressed_steps': 0,
    }


def _write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = json.dumps(data).encode('utf-8')
    path.write_bytes(raw)
    return hashlib.sha256(raw).hexdigest()


@pytest.fixture
def analysis_inputs(tmp_path):
    eval_dir = tmp_path / 'eval'
    registry = tmp_path / 'task_sets.json'
    entries = {}
    tasks = [
        {'color': 'red', 'zone_color': zone, 'template_id': template, 'block_pos': pos}
        for zone, template, pos in [
            ('red', 'base', [0.2, 0, 0.02]),
            ('red', 'eval_e1', [0.28, 0, 0.02]),
            ('blue', 'base', [-0.35, 0, 0.02]),
        ]
    ]
    task_sets = {'main': tasks, 'l1': tasks[:1], 'l2': tasks[1:2], 'l3': tasks[2:]}
    for set_id, rows in task_sets.items():
        filename = f'{set_id}.json'
        digest = _write_json(tmp_path / filename, {'tasks': rows})
        entries[set_id] = {'source_path': filename, 'sha256': digest, 'count': len(rows)}
    _write_json(registry, {'schema_version': 1, 'task_sets': entries})
    result = {
        'summary': {
            'provenance': {
                'tasks_sha256': entries['main']['sha256'],
                'checkpoint': '/checkpoints/050000/pretrained_model',
            },
            'official_outcome': {'pass': False},
            'formal_qualification': {'qualified': True},
        },
        'results': [
            dict(_episode([0.02], [(0.02, True)], success=True),
                 index=0, color='red', template_id='base'),
            dict(_episode([0.08]), index=1, color='red',
                 template_id='eval_e1', failure_stage='grasp'),
            dict(_episode([0.08]), index=2, color='red',
                 template_id='base', failure_stage='grasp'),
        ],
    }
    _write_json(eval_dir / 'formal/result.json', result)
    args = (eval_dir, registry, 'main', {'L1': 'l1', 'L2': 'l2', 'L3': 'l3'})
    return args, entries, result


def test_build_analysis_formal_only(analysis_inputs):
    args, entries, result = analysis_inputs
    analysis = build_analysis(*args, contrast_set='unused')
    formal = analysis['formal']
    assert (formal['successes'], formal['n']) == (1, 3)
    assert formal['by_layer']['L1']['successes'] == 1
    assert formal['by_layer']['L2']['n'] == 1
    assert formal['closest_distance']['all']['median'] == 0.08
    assert formal['official_outcome'] == result['summary']['official_outcome']
    assert formal['formal_qualification'] == result['summary']['formal_qualification']
    assert analysis['schema_version'] == 1
    assert analysis['thresholds']['step_limit'] == 1500
    assert analysis['input_sha256']['task_sets']['main'] == entries['main']['sha256']
    assert analysis['contrast'] is analysis['english_ref'] is analysis['safety_record'] is None
    assert analysis['learning_curve'] == {
        'layer': 'L1', 'record_only': True, 'has_intermediate': False,
        'points': [{
            'step': 50000, 'checkpoint': '/checkpoints/050000/pretrained_model',
            'source': 'formal/result.json', 'n': 1, 'successes': 1,
        }],
    }


def test_build_analysis_rejects_result_task_hash_mismatch(analysis_inputs):
    args, _, result = analysis_inputs
    result['summary']['provenance']['tasks_sha256'] = '0' * 64
    _write_json(args[0] / 'formal/result.json', result)
    with pytest.raises(ValueError, match='formal/result.json: tasks_sha256 mismatch'):
        build_analysis(*args)


def test_build_analysis_rejects_registry_task_hash_mismatch(analysis_inputs):
    args, _, _ = analysis_inputs
    path = args[1].parent / 'l2.json'
    path.write_bytes(path.read_bytes() + b'\n')
    with pytest.raises(ValueError, match='registry sha256 mismatch.*l2'):
        build_analysis(*args)


def test_build_analysis_requires_formal(analysis_inputs):
    args, _, _ = analysis_inputs
    (args[0] / 'formal/result.json').unlink()
    with pytest.raises(FileNotFoundError, match='formal/result.json'):
        build_analysis(*args)


def test_analysis_cli_optional_results(tmp_path, analysis_inputs):
    (eval_dir, registry, _, _), entries, result = analysis_inputs
    for step in ('010000', '2000'):
        _write_json(eval_dir / f'intermediate_{step}/result.json', {
            'summary': {'provenance': {'tasks_sha256': entries['l1']['sha256']}},
            'results': result['results'][:1],
        })
    _write_json(eval_dir / 'contrast/result.json', result)
    _write_json(eval_dir / 'english_ref/result.json', {
        'summary': {}, 'results': [_episode([0.02], [(0.02, True)], success=True)],
    })
    _write_json(eval_dir / 'safety_record.json', {'checked': 10})
    criteria = tmp_path / 'floors.json'
    digest = _write_json(criteria, {'default_min': 2, 'overrides': {'red->red': 1}})
    out = tmp_path / 'analysis.json'
    assert main([
        '--eval-dir', str(eval_dir), '--registry', str(registry), '--main-set', 'main',
        '--layer', 'L1=l1', '--layer', 'L2=l2', '--layer', 'L3=l3',
        '--contrast-set', 'main', '--floor-criteria', str(criteria), '--out-json', str(out),
    ]) == 0
    analysis = json.loads(out.read_text(encoding='utf-8'))
    points = analysis['learning_curve']['points']
    assert [(p['step'], p['successes'], p['n']) for p in points] == [
        (2000, 1, 1), (10000, 1, 1), (50000, 1, 1),
    ]
    assert analysis['learning_curve']['has_intermediate'] is True
    assert analysis['contrast']['successes'] == 1
    assert analysis['english_ref']['funnel']['success'] == 1
    assert analysis['safety_record'] == {'checked': 10}
    assert analysis['formal']['all_floors_met'] is False
    assert analysis['formal']['combo_floors']['red->red']['met'] is True
    assert analysis['input_sha256']['floor_criteria'] == digest


def test_render_markdown():
    stages = {
        'reach_0.06': 8, 'enter_0.03': 7, 'close_inside': 6,
        'grasp_established': 6, 'success': 5,
    }
    analysis = {
        'formal': {
            'n': 10, 'successes': 5, 'official_outcome': {'pass': False},
            'formal_qualification': {'qualified': True},
            'funnel': stages, 'failure_breakdown': {'grasp': 4, 'lift': 1},
            'grasp_to_success_rate': 5 / 6,
            'grasp_failure_types': {
                'reach_not_met': 2, 'sphere_not_entered': 1, 'no_close_inside': 1,
                'closed_without_attachment': 0,
            },
            'closest_distance': {'all': {'median': 0.024, 'q1': 0.02, 'q3': 0.034}},
            'closest_offset': {'dz_median': -0.002, 'approach_breakdown': {'descent_block': 1}},
            'distance_over_time': {
                'timeouts': 2, 'success': {'early_mean_median': 0.1, 'late_mean_median': 0.03},
            },
            'close_behavior': {
                'close_count_median': {'success': 1}, 'first_close_dist_median': 0.023,
                'gate_suppressed_steps': 1200,
            },
            'by_band': {'near_lt_0.25': {'n': 4, 'successes': 2,
                                        'grasp_failure_types': {'reach_not_met': 1}}},
            'by_combo': {'red->red': {'n': 10, 'successes': 5}},
            'combo_floors': {'red->red': {'floor': 5, 'met': True}},
            'by_layer': {'L1': {'n': 10, 'successes': 5, 'funnel': stages}},
        },
        'learning_curve': {'layer': 'L1', 'points': [
            {'step': 10000, 'n': 10, 'successes': 3, 'source': 'intermediate_010000/result.json'},
            {'step': 50000, 'n': 10, 'successes': 5, 'source': 'formal/result.json'},
        ]},
        'contrast': {'n': 10, 'successes': 2},
        'english_ref': {'funnel': {'success': 1}, 'failure_breakdown': {'grasp': 3}},
        'safety_record': {'nonfinite_action_steps': 0},
    }
    draft = render_markdown(analysis)
    assert draft.splitlines()[2] == 'この下書きは数値と分類のみ。解釈は人が記入する'
    sections = draft.split('\n## ')[1:]
    assert [section.splitlines()[0] for section in sections] == [
        '概要', 'ファネル', '失敗段階の内訳と掴んだ後の転換率', 'grasp 失敗の型',
        '最接近距離と最接近時のずれ', '時間変化と閉じの挙動', '配置区分別',
        '組み合わせ別とフロア', '階層別', '学習曲線', '対照・参考実行',
    ]
    for section in sections:
        assert section.count('### 読み取り（人が記入）') == 1
        assert section.rstrip().endswith('\n\n### 読み取り（人が記入）')
    for value in (
        '5/10（50.0%）', 'official_outcome `{"pass": false}`',
        'formal_qualification `{"qualified": true}`', '安全確認 `{"nonfinite_action_steps": 0}`',
        '| 球侵入（0.03 m以内） | 7 | 1 |', 'grasp 4件・lift 1件', '83.3%（5/6）',
        '| 閉じたが付着せず | 0 |', '| all | 0.0240 | 0.0200 | 0.0340 |',
        '-0.0020 m', 'descent_block 1件', '| success | 0.1000 | 0.0300 |',
        '時間切れ 2件', '（success） 1回', '0.0230 m', '1,200',
        '| near_lt_0.25 | 2/4 | 50.0% | reach_not_met 1件 |',
        '| red->red | 5/10 | 50.0% | 5 | 達成 |', '| L1 | 5/10 | 50.0% | 8 | 7 | 6 | 6 | 5 |',
        '記録のみ', '| 010000 | 3/10 | 30.0% |', '| 050000（最終） | 5/10 | 50.0% |',
        '### 対照', '2/10（20.0%）', '### 英語参考', 'grasp 3件',
    ):
        assert value in draft


def test_render_markdown_percentage_rounding():
    draft = render_markdown({
        'formal': {'n': 8, 'successes': 1, 'grasp_to_success_rate': 49 / 400},
        'learning_curve': {'points': [{'step': 20000, 'n': 240, 'successes': 63}]},
    })
    assert '1/8（12.5%）' in draft
    assert '掴み成立後の転換率 12.3%' in draft
    assert '| 020000 | 63/240 | 26.3% |' in draft


def test_render_markdown_without_optional_sections_or_official_outcome():
    draft = render_markdown({
        'formal': {'n': 1, 'successes': 1, 'by_combo': {'red->red': {'n': 1, 'successes': 1}}},
        'contrast': None, 'english_ref': None, 'safety_record': None,
    })
    assert [line for line in draft.splitlines() if line.startswith('## ')] == [
        '## 概要', '## 組み合わせ別',
    ]
    assert '1/1（100.0%）' in draft
    for value in ('official_outcome', 'pass', '合格', '判定', 'フロア', '安全確認'):
        assert value not in draft


@pytest.mark.parametrize('with_json', [False, True])
def test_analysis_cli_markdown(tmp_path, analysis_inputs, with_json):
    (eval_dir, registry, _, _), _, _ = analysis_inputs
    out_md = tmp_path / 'draft.md'
    out_json = tmp_path / 'analysis.json'
    args = [
        '--eval-dir', str(eval_dir), '--registry', str(registry), '--main-set', 'main',
        '--layer', 'L1=l1', '--layer', 'L2=l2', '--layer', 'L3=l3', '--out-md', str(out_md),
    ]
    if with_json:
        args.extend(['--out-json', str(out_json)])
    assert main(args) == 0
    draft = out_md.read_text(encoding='utf-8')
    assert '1/3（33.3%）' in draft
    assert '## 対照・参考実行' not in draft
    if with_json:
        assert draft == render_markdown(json.loads(out_json.read_text(encoding='utf-8')))
    else:
        assert not out_json.exists()


def _round_analysis(n, successes, main_hash='main-hash', layer_hash='layer-hash'):
    return {
        'input_sha256': {'task_sets': {'main': main_hash, 'layer': layer_hash}},
        'formal_task_sets': {'main': 'main', 'by_layer': {'L1': 'layer'}},
        'formal': {
            'n': n, 'successes': successes,
            'by_layer': {'L1': {'n': n, 'successes': successes}},
            'funnel': {'success': successes},
            'grasp_failure_types': {'reach_not_met': n - successes},
            'by_band': {'near_lt_0.25': {'n': n, 'successes': successes}},
        },
    }


def test_compare_rounds_counts_and_points():
    diff = compare_rounds(_round_analysis(8, 2), _round_analysis(10, 4))
    for comparison in (diff['overall'], diff['by_layer']['L1'], diff['by_band']['near_lt_0.25']):
        assert comparison['previous'] == {'n': 8, 'successes': 2, 'success_rate': 0.25}
        assert comparison['current'] == {'n': 10, 'successes': 4, 'success_rate': 0.4}
        assert comparison['delta'] == {'n': 2, 'successes': 2, 'success_rate_pp': 15.0}
    assert diff['funnel']['success'] == {'previous': 2, 'current': 4, 'delta': 2}
    assert diff['grasp_failure_types']['reach_not_met'] == {
        'previous': 6, 'current': 6, 'delta': 0,
    }
    empty_band = _round_analysis(0, 0)
    empty_band['formal']['by_band'] = {}
    band = compare_rounds(empty_band, _round_analysis(10, 4))['by_band']['near_lt_0.25']
    assert band['previous']['success_rate'] is None
    assert band['delta'] == {'n': 10, 'successes': 4, 'success_rate_pp': None}


@pytest.mark.parametrize('legacy', [False, True])
def test_compare_rounds_task_sha256_note(legacy):
    previous = _round_analysis(8, 2, main_hash='old-main', layer_hash='old-layer')
    current = _round_analysis(10, 4, main_hash='new-main', layer_hash='new-layer')
    if legacy:
        del previous['formal_task_sets']
    note = '別のタスク集（タスク単位の対応比較は不可）'
    current['previous_round_diff'] = compare_rounds(previous, current)
    draft = render_markdown(current)
    assert draft.count(note) == 5
    assert '| 全体 | 2/8、25.0% | 4/10、40.0% | +2／+2、+15.0ポイント |' in draft
    assert note in render_next_round_skeleton(current)

    current['previous_round_diff'] = compare_rounds(current, current)
    assert note not in render_markdown(current)
    if not legacy:
        current['input_sha256']['task_sets']['layer'] = 'old-layer'
        current['previous_round_diff'] = compare_rounds(previous, current)
        assert all(note not in line for line in render_markdown(current).splitlines()
                   if line.startswith('| L1 |'))


@pytest.mark.parametrize('with_registration', [True, False])
def test_next_round_skeleton(with_registration):
    analysis = _round_analysis(10, 4)
    analysis['formal']['grasp_failure_types'] = {
        'sphere_not_entered': 2, 'reach_not_met': 2,
        'closed_without_attachment': 0, 'no_close_inside': 3,
    }
    analysis['learning_curve'] = {'layer': 'L1', 'points': [
        {'step': 10000, 'n': 8, 'successes': 2},
        {'step': 20000, 'n': 10, 'successes': 4, 'source': 'formal/result.json'},
    ]}
    if with_registration:
        analysis['formal']['combo_floors'] = {
            'red->red': {'floor': 5, 'n': 10, 'successes': 4, 'met': False},
            'blue->blue': {'floor': 2, 'n': 10, 'successes': 2, 'met': True},
        }
    registration = {'conditions': {'language': 'ja'}, 'pass_line': {'successes': 8}}
    skeleton = render_next_round_skeleton(analysis, registration if with_registration else None)
    sections = dict(section.split('\n', 1) for section in skeleton.split('\n## ')[1:])
    assert list(sections) == [
        '結果の要約', '切り分け案', '変更点の候補', '維持する条件', '事前登録が要る変更', '実施の分割',
    ]
    assert all(not sections[heading].strip() for heading in (
        '切り分け案', '変更点の候補', '事前登録が要る変更', '実施の分割',
    ))
    assert '| 010000 → 020000（最終） | +2／+2、+15.0ポイント |' in sections['結果の要約']
    ranking = ['球内閉なし', '到達未達', '球侵入未達', '閉じたが付着せず']
    assert [line.split(' | ')[0][2:] for line in skeleton.splitlines()
            if line.startswith(tuple(f'| {label} |' for label in ranking))] == ranking
    if with_registration:
        quoted = sections['維持する条件'].strip().splitlines()
        assert quoted[0] == '> ```json'
        assert quoted[-1] == '> ```'
        assert json.loads('\n'.join(line[2:] for line in quoted[1:-1])) == registration
        assert 'red->red 4/10（下限 5）' in sections['結果の要約']
        assert 'blue->blue' not in sections['結果の要約']
    else:
        assert not sections['維持する条件'].strip()
        assert 'フロア' not in sections['結果の要約']


def test_analysis_cli_previous_and_skeleton(tmp_path, analysis_inputs):
    (eval_dir, registry, _, _), _, _ = analysis_inputs
    previous = tmp_path / 'previous.json'
    digest = _write_json(previous, _round_analysis(2, 0))
    registration = tmp_path / 'registration.json'
    _write_json(registration, {'conditions': {'language': 'ja'}, 'pass_line': 2})
    skeleton = tmp_path / 'skeleton.md'
    out = tmp_path / 'analysis.json'
    args = [
        '--eval-dir', str(eval_dir), '--registry', str(registry), '--main-set', 'main',
        '--layer', 'L1=l1', '--layer', 'L2=l2', '--layer', 'L3=l3',
        '--previous', str(previous), '--registration', str(registration),
        '--skeleton-out', str(skeleton),
    ]
    assert main(args) == 0
    assert '### ファネル' in skeleton.read_text(encoding='utf-8')
    assert main([*args, '--out-json', str(out)]) == 0
    analysis = json.loads(out.read_text(encoding='utf-8'))
    assert analysis['input_sha256']['previous_analysis'] == digest
    assert analysis['previous_round_diff']['overall']['current']['successes'] == 1
