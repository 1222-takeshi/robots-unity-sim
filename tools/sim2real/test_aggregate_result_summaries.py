"""合成した結果サマリを使い、ROS なしで横断集計を検証する。"""
import json

import pytest

from aggregate_result_summaries import build_aggregation, main, render_text
from make_result_summary import build_summary
from test_make_result_summary import localization_result, meta


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding='utf-8')
    return path


def entry(run_id, status, *, filename='eval_result.json', scenario='house',
          kind='mapping', started_at=None):
    """2輪側の評価エントリーを合成する。"""
    run = {'run_id': run_id, 'robot': 'diffdrive', 'repo': 'diff-drive-robot',
           'path': f'/runs/{run_id}'}
    if scenario is not None:
        run['scenario'] = {'name': scenario}
    if started_at is not None:
        run['started_at'] = started_at
    return {
        'run': run,
        'evaluation': {'kind': kind, 'tool': {'name': 'eval', 'repo': run['repo']}},
        'verdict': {'status': status, 'source': {'file': filename, 'field': 'overall_pass'}},
        'artifacts': [f"{run['path']}/{filename}"],
    }


def write_summary(path, entries):
    return write_json(path, {'format': 'result-summary', 'version': 1, 'entries': entries})


def aggregate(tmp_path, *entries):
    return build_aggregation([write_summary(tmp_path / 'summary.json', list(entries))])


def test_single_entry(tmp_path):
    """単独のエントリーは派生名でも正本として数える。"""
    started_at = '2026-12-01T00:00:00Z'
    result = aggregate(tmp_path, entry('a', 'pass', filename='eval_result2.json',
                                       started_at=started_at))
    target, = result['targets']
    assert target['counts'] == {'pass': 1, 'fail': 0, 'invalid': 0, 'unjudged': 0, 'error': 0}
    assert target['pass_rate'] == 1
    assert target['runs_counted'] == target['entries_counted'] == target['entries_total'] == 1
    assert target['entries_not_counted'] == 0
    assert target['trials'] == [
        {'run_id': 'a', 'started_at': started_at, 'status': 'pass', 'canonical': True},
    ]


@pytest.mark.parametrize('use_artifact', [False, True])
def test_fixed_name_across_inputs(tmp_path, use_artifact):
    """別々のサマリにある同種の評価から固定名の正本を選ぶ。"""
    selected = entry('a', 'pass', filename='/results/eval_result.json')
    if use_artifact:
        del selected['verdict']['source']
    else:
        selected['artifacts'] = ['/results/eval_result2.json']
    first = write_summary(tmp_path / 'a.json', [selected])
    second = write_summary(tmp_path / 'b.json', [
        entry('a', 'fail', filename='eval_result2.json'),
    ])
    target, = build_aggregation([second, first])['targets']
    assert target['counts']['pass'] == 1
    assert target['counts']['fail'] == 0
    assert target['entries_counted'] == target['entries_not_counted'] == 1
    assert target['entries_total'] == 2


@pytest.mark.parametrize('names', [
    ('eval_result2.json', 'eval_result3.json'),
    ('eval_result.json', 'eval_result.json'),
])
def test_ambiguous_canonical(tmp_path, names):
    """どの段にも一致しない場合や、同じ段に複数一致する場合は数えない。"""
    inputs = [write_summary(tmp_path / f'{i}.json', [entry('a', 'pass', filename=name)])
              for i, name in enumerate(names)]
    target, = build_aggregation(inputs)['targets']
    assert target['runs_counted'] == target['entries_counted'] == 0
    assert target['entries_total'] == target['entries_not_counted'] == 2


@pytest.mark.parametrize(('kind', 'preferred', 'other'), [
    ('mapping', 'mapping_result.json', 'eval_result.json'),
    ('odometry', 'odom_result.json', 'eval_result.json'),
    ('arrival', 'arrival_result.json', 'arrival_result2.json'),
])
def test_preferred_canonical_name(tmp_path, kind, preferred, other):
    target, = aggregate(tmp_path, entry('a', 'pass', kind=kind, filename=other),
                        entry('a', 'fail', kind=kind, filename=preferred))['targets']
    assert target['counts']['fail'] == target['entries_counted'] == 1
    assert target['counts']['pass'] == 0


def test_canonical_group_ignores_path(tmp_path):
    selected = entry('a', 'pass', filename='mapping_result.json')
    derived = entry('a', 'fail', filename='mapping_result2.json')
    derived['run']['path'] = '/copied/a'
    target, = aggregate(tmp_path, derived, selected)['targets']
    assert target['counts']['pass'] == target['entries_counted'] == 1
    assert target['entries_total'] == 2
    assert target['trials'] == [
        {'run_id': 'a', 'started_at': None, 'status': 'fail', 'canonical': False},
        {'run_id': 'a', 'started_at': None, 'status': 'pass', 'canonical': True},
    ]


def test_source_file_takes_precedence_over_artifacts(tmp_path):
    derived = entry('a', 'fail', filename='mapping_result2.json')
    derived['artifacts'] = ['/runs/a/mapping_result.json']
    selected = entry('a', 'pass', filename='mapping_result.json')
    target, = aggregate(tmp_path, derived, selected)['targets']
    assert target['counts']['pass'] == target['entries_counted'] == 1


@pytest.mark.parametrize(('judged', 'expected'), [(('pass', 'fail'), 0.5), ((), None)])
def test_pass_rate(tmp_path, judged, expected):
    """合否の母数には pass と fail だけを含める。"""
    statuses = (*judged, 'invalid', 'error', 'unjudged')
    result = aggregate(tmp_path, *(entry(str(i), status) for i, status in enumerate(statuses)))
    target, = result['targets']
    assert target['pass_rate'] == result['totals']['pass_rate'] == expected
    assert target['entries_counted'] == len(statuses)


@pytest.mark.parametrize(('statuses', 'current', 'maximum'), [
    (('pass', 'pass', 'invalid', 'pass'), 3, 3),
    (('pass', 'fail', 'pass'), 1, 1),
    (('pass', 'error', 'unjudged', 'pass'), 2, 2),
    (('pass', 'pass', 'fail', 'pass'), 1, 2),
])
def test_consecutive_pass(tmp_path, statuses, current, maximum):
    """時刻がなければ入力順に連続合格を追跡する。"""
    target, = aggregate(tmp_path, *(entry(str(i), status)
                                    for i, status in enumerate(statuses)))['targets']
    assert target['consecutive_pass'] == {'current': current, 'max': maximum}


def test_started_at_order(tmp_path):
    """入力順が逆でも、時差を考慮した開始時刻順で追跡する。"""
    target, = aggregate(
        tmp_path,
        entry('c', 'fail', started_at='2026-12-01T00:00:00Z'),
        entry('b', 'pass', started_at='2026-12-01T08:00:00+09:00'),
        entry('a', 'pass', started_at='2026-11-30T22:00:00Z'),
    )['targets']
    assert target['consecutive_pass'] == {'current': 0, 'max': 2}
    assert [trial['run_id'] for trial in target['trials']] == ['a', 'b', 'c']


def test_missing_started_at_sorts_last(tmp_path):
    target, = aggregate(
        tmp_path,
        entry('c', 'pass'),
        entry('a', 'pass', started_at='2026-12-01T00:00:00Z'),
        entry('b', 'fail', started_at='2026-12-01T01:00:00Z'),
    )['targets']
    assert target['consecutive_pass'] == {'current': 1, 'max': 1}
    assert [trial['run_id'] for trial in target['trials']] == ['a', 'b', 'c']
    assert target['trials'][-1]['started_at'] is None


@pytest.mark.parametrize(('statuses', 'current'), [
    (('pass', 'fail'), 0),
    (('fail', 'pass'), 1),
])
def test_equal_started_at_keeps_input_order(tmp_path, statuses, current):
    target, = aggregate(
        tmp_path, *(entry(str(i), status, started_at='2026-12-01T00:00:00Z')
                    for i, status in enumerate(statuses)),
    )['targets']
    assert target['consecutive_pass'] == {'current': current, 'max': 1}
    assert [trial['status'] for trial in target['trials']] == list(statuses)


def test_targets_and_totals(tmp_path):
    """同じ run に属する異なる kind は全体では1 run として数える。"""
    result = aggregate(tmp_path, entry('a', 'pass'),
                       entry('b', 'fail', scenario=None),
                       entry('a', 'pass', kind='arrival', filename='arrival_result.json'))
    assert [(target['scenario'], target['kind']) for target in result['targets']] == [
        (None, 'mapping'), ('house', 'arrival'), ('house', 'mapping'),
    ]
    assert result['totals'] == {
        'counts': {'pass': 2, 'fail': 1, 'invalid': 0, 'unjudged': 0, 'error': 0},
        'pass_rate': 2 / 3, 'runs_counted': 2, 'entries_counted': 3,
        'entries_total': 3, 'entries_not_counted': 0,
    }


def test_total_runs_counted_distinguishes_repos(tmp_path):
    first = entry('a', 'pass')
    second = entry('a', 'pass')
    second['run']['repo'] = 'other-repo'
    result = aggregate(tmp_path, first, second)
    assert [target['runs_counted'] for target in result['targets']] == [1, 1]
    assert result['totals']['runs_counted'] == 2


def test_invalid_entries_are_excluded(tmp_path, capsys):
    missing = entry('b', 'pass')
    del missing['run']['repo']
    result = aggregate(tmp_path, missing, 'broken', entry('a', 'pass'))
    assert result['invalid_entries'] == 2
    target, = result['targets']
    assert target['counts']['pass'] == target['entries_total'] == 1
    assert result['totals']['entries_total'] == 1
    assert capsys.readouterr().err.count('警告:') == 2


@pytest.mark.parametrize('started_at', ['broken', '', 0, None])
def test_invalid_started_at_sorts_last(tmp_path, capsys, started_at):
    malformed = entry('b', 'pass')
    malformed['run']['started_at'] = started_at
    result = aggregate(tmp_path, malformed,
                       entry('a', 'fail', started_at='2026-12-01T00:00:00Z'))
    assert result['invalid_entries'] == 0
    target, = result['targets']
    assert target['counts']['pass'] == target['counts']['fail'] == 1
    assert target['consecutive_pass'] == {'current': 1, 'max': 1}
    assert [trial['run_id'] for trial in target['trials']] == ['a', 'b']
    assert target['trials'][-1]['started_at'] == started_at
    assert capsys.readouterr().err.count('警告: 不正な run.started_at') == 1


def test_converter_integration(tmp_path):
    """変換器が生成した replay_compare をそのまま未判定として数える。"""
    root = tmp_path / 'recordings'
    run = root / 'a'
    write_json(run / 'meta.json', {'run_id': 'a', 'robot': 'diffdrive'})
    reference = {'run_id': 'a', 'dir': str(run)}
    write_json(run / 'compare.json', {
        'run_a': reference, 'run_b': reference, 'stamp_axis': {'comparable': True},
    })
    summary = write_json(tmp_path / 'summary.json', build_summary([str(root)]))
    target, = build_aggregation([summary])['targets']
    assert target['kind'] == 'replay_compare'
    assert target['counts']['unjudged'] == target['runs_counted'] == 1
    assert target['pass_rate'] is None


def test_localization_converter_integration(tmp_path):
    root = tmp_path / 'eval'
    run = root / 'run-loc'
    write_json(run / 'meta.json', meta('run-loc'))
    write_json(run / 'localization' / 'result.json', localization_result(True))
    data = build_summary([str(root)])
    converted, = data['entries']
    assert converted['verdict']['source']['file'] == 'result.json'
    summary = write_json(tmp_path / 'summary.json', data)
    target, = build_aggregation([summary])['targets']
    assert target['kind'] == 'localization'
    assert target['counts']['pass'] == target['entries_counted'] == 1


def test_skipped_inputs_and_cli(tmp_path, capsys):
    """直下の入力を名前順で読み、様式外のファイルを警告付きで除外する。"""
    root = tmp_path / 'inputs'
    valid_b = write_summary(root / 'b.json', [entry('b', 'pass')])
    valid_a = write_summary(root / 'a.json', [entry('a', 'fail')])
    wrong_format = write_json(root / 'c.json', {'format': 'other', 'version': 1})
    wrong_version = write_json(root / 'd.json', {'format': 'result-summary', 'version': 2})
    write_summary(root / 'nested' / 'summary.json', [entry('c', 'pass')])

    assert main([str(root)]) == 0
    captured = capsys.readouterr()
    result = json.loads(captured.out)
    assert result['inputs'] == [str(valid_a), str(valid_b)]
    assert [item['path'] for item in result['skipped_inputs']] == [
        str(wrong_format), str(wrong_version),
    ]
    assert all(item['reason'] for item in result['skipped_inputs'])
    assert str(wrong_format) in captured.err and str(wrong_version) in captured.err

    assert main([str(root), '--text']) == 0
    assert capsys.readouterr().out.startswith('robot')
    output = tmp_path / 'aggregation.json'
    assert main([str(root), '--out', str(output), '--text']) == 0
    table = capsys.readouterr().out
    assert 'TOTAL' in table and '50.0%' in table
    summary_table, trials_table = table.strip().split('\n\n')
    assert summary_table.splitlines()[-1].startswith('TOTAL')
    assert [row.split() for row in trials_table.splitlines()] == [
        ['robot', 'repo', 'scenario', 'kind', 'started_at', 'run_id', 'status', 'canonical'],
        ['diffdrive', 'diff-drive-robot', 'house', 'mapping', '-', 'a', 'fail', 'yes'],
        ['diffdrive', 'diff-drive-robot', 'house', 'mapping', '-', 'b', 'pass', 'yes'],
    ]
    assert json.loads(output.read_text(encoding='utf-8'))['totals'] == result['totals']


def test_empty_trial_table_is_omitted(tmp_path):
    result = aggregate(tmp_path)
    assert len(render_text(result).splitlines()) == 2
    result = aggregate(tmp_path, entry('a', 'pass'))
    result['targets'][0]['trials'] = []
    assert len(render_text(result).splitlines()) == 3


@pytest.mark.parametrize('status', ['unknown', None])
def test_unknown_status(tmp_path, capsys, status):
    """未知の状態は全件数に残し、判定の内訳から除く。"""
    candidate = entry('a', status)
    if status is None:
        del candidate['verdict']['status']
    target, = aggregate(tmp_path, candidate)['targets']
    assert target['entries_total'] == target['entries_not_counted'] == 1
    assert target['entries_counted'] == 0
    assert target['trials'] == [
        {'run_id': 'a', 'started_at': None, 'status': status, 'canonical': True},
    ]
    assert f'不明な verdict.status {status!r}' in capsys.readouterr().err


def test_unknown_canonical_status_does_not_promote_derived_entry(tmp_path, capsys):
    target, = aggregate(
        tmp_path,
        entry('a', 'unknown', filename='mapping_result.json'),
        entry('a', 'pass', filename='mapping_result2.json'),
    )['targets']
    assert target['runs_counted'] == target['entries_counted'] == 0
    assert target['entries_total'] == target['entries_not_counted'] == 2
    assert 'unknown' in capsys.readouterr().err
