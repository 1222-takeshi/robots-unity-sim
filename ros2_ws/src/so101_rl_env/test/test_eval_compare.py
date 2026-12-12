"""合成した評価バッチで集計、比較、出力を検証する。"""

from contextlib import contextmanager
import csv
import fcntl
import json
import multiprocessing
from pathlib import Path

import pytest

from so101_rl_env.eval_compare import compare_batches, load_batch, main, summarize_batch


_FORK = multiprocessing.get_context('fork')
_CLI_TIMEOUT = 3


@contextmanager
def _cli_process(target, *args):
    process = _FORK.Process(target=target, args=args)
    process.start()
    try:
        yield
        process.join(_CLI_TIMEOUT)
        assert process.exitcode == 0, f'CLI の終了コード: {process.exitcode}'
    finally:
        if process.is_alive():
            process.kill()
            process.join(_CLI_TIMEOUT)
        process.close()


def _json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding='utf-8')


def _row(key, seed, **overrides):
    return dict(dict(
        row_key=key, run_id=f'run-{seed}', train_seed=seed, step=100,
        entry='formal', purpose='development', task_set_id='tasks',
        checkpoint=f'/checkpoints/{seed}', dataset_root='/dataset',
        dataset_repo_id='so101/synthetic', n_action_steps=None,
        gate={'state': 'ready'}, tasks_sha256='abc', n_planned=4,
    ), **overrides)


def _task(index, success, stage='reach', diagnostic=False):
    task = dict(index=index, color='red', success=success,
                failure_stage='success' if success else stage, steps=10 + index)
    if diagnostic:
        task.update(object_pos=[0, 0, 0], trace={'dist': [0.01], 'dist_xy': [0.01], 'dz': [0]},
                    grasp_events=[{'step': 0, 'attached_after': success}])
    else:
        task['block_pos'] = [0, 0, 0]
    return task


def _batch(directory, rows, *, batch_id='example'):
    _json(directory / 'plan.json', dict(batch_id=batch_id, registration_ref='reg-1',
                                      rows=[row for row, _, _, _ in rows]))
    for row, gate, state, tasks in rows:
        if state is None:
            continue
        path = directory / 'rows' / row['row_key']
        _json(path / 'eval_record.json', dict(
            gate_state=gate, execution_state=state, n_done=len(tasks),
            successes=sum(task['success'] for task in tasks), wall_time_s=2.5,
        ))
        if tasks:
            raw = {'results': tasks}
            if row['entry'] == 'formal':
                raw['summary'] = {'mean_steps': 19}
            _json(path / 'raw.json', raw)
    return directory


def _completed(row, successes):
    tasks = [_task(i, i < successes, diagnostic=row['entry'] == 'diagnostic')
             for i in range(row['n_planned'])]
    return row, 'ready', 'completed', tasks


def _csv(path):
    with path.open(newline='', encoding='utf-8') as source:
        return list(csv.DictReader(source))


@pytest.mark.parametrize(('command', 'output', 'held_role'), [
    ('summarize', 'summary.json', 'current'),
    ('compare', 'compare.json', 'baseline'),
    ('compare', 'compare.json', 'current'),
])
def test_cli_waits_for_batch_lock(tmp_path, monkeypatch, command, output, held_role):
    current_row = _row('current', 1)
    batch = _batch(tmp_path / 'batch', [_completed(current_row, 2)])
    argv = [command, '--batch-dir', str(batch)]
    held_dir = batch
    if command == 'compare':
        baseline = _batch(tmp_path / 'baseline', [_completed(_row('old', 1), 1)])
        argv += ['--baseline-dir', str(baseline)]
        if held_role == 'baseline':
            held_dir = baseline

    lock_path = held_dir / '.lock'
    attempted = _FORK.Event()
    flock = fcntl.flock

    def observe_flock(lock, operation):
        if Path(lock.name).resolve() == lock_path.resolve():
            # 実際に競合したことを通知してから、通常のブロッキング取得に戻る。
            with pytest.raises(BlockingIOError):
                flock(lock, operation | fcntl.LOCK_NB)
            attempted.set()
        return flock(lock, operation)

    with lock_path.open('a') as held_lock:
        flock(held_lock, fcntl.LOCK_EX)
        monkeypatch.setattr(fcntl, 'flock', observe_flock)

        def run_cli():
            # fork で引き継いだ保持側のファイル記述子を閉じる。
            held_lock.close()
            main(argv)

        with _cli_process(run_cli):
            assert attempted.wait(_CLI_TIMEOUT), 'CLI が保持中のロックを取得しに来なかった'
            assert not (batch / output).exists()
            if command == 'compare' and held_role == 'current':
                _batch(batch, [_completed(current_row, 3)])
            flock(held_lock, fcntl.LOCK_UN)

    data = json.loads((batch / output).read_text(encoding='utf-8'))
    if command == 'summarize':
        assert data == summarize_batch(batch)
        assert (batch / 'report.md').is_file()
    else:
        assert data == compare_batches(batch, baseline)
        assert (batch / 'compare.md').is_file()


@pytest.mark.parametrize('alias_type', ['directory', 'symlink', 'hardlink'])
def test_cli_compares_batches_sharing_lock(tmp_path, alias_type):
    batch = _batch(tmp_path / 'batch', [_completed(_row('current', 1), 2)])
    alias = tmp_path / 'alias'
    if alias_type == 'directory':
        alias.symlink_to(batch, target_is_directory=True)
    else:
        _batch(alias, [_completed(_row('old', 1), 1)])
        lock = batch / '.lock'
        lock.touch()
        if alias_type == 'symlink':
            (alias / '.lock').symlink_to(lock)
        else:
            (alias / '.lock').hardlink_to(lock)

    with _cli_process(main, ['compare', '--batch-dir', str(batch), '--baseline-dir', str(alias)]):
        pass

    data = json.loads((batch / 'compare.json').read_text(encoding='utf-8'))
    assert data == compare_batches(batch, alias)


def test_display_states(tmp_path):
    cases = [
        ('stopped', 'completed', 'gate_stopped'),
        ('pending', 'failed', 'gate_pending'),
        ('ready', 'failed', 'failed'),
        ('ready', 'missing', 'missing'),
        ('ready', 'completed', 'completed'),
        ('stopped', None, 'not_started'),
    ]
    _batch(tmp_path, [(_row(f'r{i}', i), gate, execution, [_task(0, True)])
                      for i, (gate, execution, _) in enumerate(cases)])
    batch = load_batch(tmp_path)
    expected = [state for _, _, state in cases]
    assert [row['display_state'] for row in batch['rows']] == expected
    assert batch['rows'][-1]['record'] is None
    rows = summarize_batch(tmp_path)['seed_rows']
    assert [row['state'] for row in rows] == expected
    assert [row['rate'] for row in rows] == [None, None, None, None, 1.0, None]
    assert rows[4]['result_ref'] == 'rows/r4/eval_record.json'


def test_aggregates_and_reference(tmp_path):
    _batch(tmp_path, [
        _completed(_row('one', 1, n_planned=2), 0),
        _completed(_row('two', 2), 2),
        _completed(_row('three', 3, n_planned=8), 8),
        _completed(_row('four', 1, task_set_id='two-seeds'), 1),
        _completed(_row('five', 2, task_set_id='two-seeds'), 3),
        (_row('six', 3, task_set_id='two-seeds'), 'ready', None, []),
        (_row('seven', 1, task_set_id='zero-seeds'), 'pending', 'not_started', []),
    ])
    reference = {'rows': {'two': {'successes': 1, 'episodes': 4,
                                 'evidence_strength': 'poc', 'source': 'ref'}}}
    summary = summarize_batch(tmp_path, reference)
    three, two, zero = summary['aggregates']
    assert (three['n_seeds_completed'], three['n_seeds_planned']) == (3, 3)
    assert three['guard'] == 'comparable'
    assert [three[key] for key in ('mean', 'min', 'max', 'sample_sd')] == [
        0.5, 0.0, 1.0, 0.5,
    ]
    assert (two['n_seeds_completed'], two['n_seeds_planned']) == (2, 3)
    assert two['guard'] == 'reference_only'
    assert two['sample_sd'] is None
    assert zero['seed_rates'] == []
    assert all(zero[key] is None for key in ('mean', 'min', 'max', 'sample_sd'))
    assert summary['seed_rows'][1]['reference'] == {
        **reference['rows']['two'], 'diff': 0.25,
    }
    assert summary['seed_rows'][0]['reference'] is None


def test_summary_outputs_are_reproducible(tmp_path):
    late = _row('late', 1, step=200, entry='diagnostic', purpose='fixed_diagnostic')
    early = dict(late, row_key='early', step=100)
    unavailable = dict(late, row_key='no-raw', step=300)
    _batch(tmp_path, [_completed(_row('dev', 1), 2), _completed(late, 3),
                      _completed(early, 2), (unavailable, 'ready', 'completed', [])])
    reference = tmp_path / 'poc_reference.json'
    _json(reference, {'rows': {'dev': {'successes': 1, 'episodes': 4,
                                      'source': 'synthetic', 'evidence_strength': 'poc'}}})
    command = ['summarize', '--batch-dir', str(tmp_path), '--reference', str(reference)]
    main(command)
    artifacts = ['summary.json', 'summary.csv', 'figures/dev_by_seed.csv',
                 'figures/fixed_by_step.csv', 'figures/funnel.csv', 'report.md']
    original = {name: (tmp_path / name).read_bytes() for name in artifacts}
    main(command)
    assert {name: (tmp_path / name).read_bytes() for name in artifacts} == original

    summary = json.loads(original['summary.json'])
    assert summary['funnel'][-1] == {
        'row_key': 'no-raw', 'funnel': None, 'reason': 'FileNotFoundError',
    }
    dev, diag, _, empty = _csv(tmp_path / 'summary.csv')
    assert list(dev) == ['row_key', 'run_id', 'train_seed', 'step', 'purpose', 'state',
                         'successes', 'episodes', 'rate', 'grasped', 'conversion_num',
                         'conversion_den', 'mean_steps']
    assert dev['mean_steps'] == '19'
    assert dev['grasped'] == empty['mean_steps'] == ''
    assert [diag[key] for key in ('grasped', 'conversion_num', 'conversion_den',
                                  'mean_steps')] == ['3', '3', '3', '11.5']
    assert [row['kind'] for row in _csv(tmp_path / 'figures/dev_by_seed.csv')] == [
        'seed', 'mean', 'min', 'max',
    ]
    assert [row['step'] for row in _csv(tmp_path / 'figures/fixed_by_step.csv')] == [
        '100', '200', '300',
    ]
    funnel = _csv(tmp_path / 'figures/funnel.csv')
    assert [row['stage'] for row in funnel if row['row_key'] == 'late'] == [
        'reached_0.06m', 'sphere_entered', 'closed_inside_sphere', 'grasped', 'task_success',
    ]
    assert '| example | reg-1 | 10.0 |' in original['report.md'].decode()
    assert '+0.250000' in original['report.md'].decode()


@pytest.mark.parametrize(('n_seeds', 'different', 'guard'), [
    (3, {}, 'comparable'),
    (2, {}, 'reference_only'),
    (3, {'tasks_sha256': 'other'}, 'reference_only'),
    (3, {'entry': 'diagnostic'}, 'reference_only'),
])
def test_compare_group_guard(tmp_path, n_seeds, different, guard):
    current = _batch(tmp_path / 'current', [
        _completed(_row(f'new-{seed}', seed, **different), 3) for seed in range(n_seeds)
    ])
    baseline = _batch(tmp_path / 'baseline', [
        _completed(_row(f'old-{seed}', seed), 2) for seed in range(n_seeds)
    ])
    comparison = compare_batches(current, baseline)
    group, = comparison['groups']
    assert group['guard'] == guard
    assert group['headline_diff'] == (0.25 if guard == 'comparable' else None)
    assert group['tasks_sha256_match'] == ('tasks_sha256' not in different)
    assert group['entry_match'] == ('entry' not in different)
    assert len(group['current']['seed_rates']) == n_seeds
    assert len(comparison['row_pairs']) == n_seeds


@pytest.mark.parametrize('diagnostic', [False, True])
def test_compare_paired_tasks_and_cli(tmp_path, diagnostic):
    def task(index, success, stage='reach'):
        return _task(index, success, stage, diagnostic=diagnostic)

    old = _row('old', 1, entry='diagnostic' if diagnostic else 'formal')
    new = dict(old, row_key='new', n_action_steps=5, dataset_root='/new-dataset',
               dataset_repo_id='so101/new', checkpoint='/new-checkpoint')
    current = _batch(tmp_path / 'current', [(new, 'ready', 'completed', [
        task(3, False, 'grasp'), task(2, False), task(0, True), task(1, True), task(5, True),
    ])])
    baseline = _batch(tmp_path / 'baseline', [(old, 'ready', 'completed', [
        task(0, True), task(1, False), task(2, True), task(3, False), task(4, False),
    ])])
    command = ['compare', '--batch-dir', str(current), '--baseline-dir', str(baseline)]
    main(command)
    json_path, md_path = current / 'compare.json', current / 'compare.md'
    original = json_path.read_bytes(), md_path.read_bytes()
    main(command)
    assert (json_path.read_bytes(), md_path.read_bytes()) == original

    pair, = json.loads(original[0])['row_pairs']
    assert pair['condition_diffs'] == {
        field: {'baseline': old[field], 'current': new[field]} for field in
        ('n_action_steps', 'dataset_root', 'dataset_repo_id', 'checkpoint')
    }
    stats = pair['paired']
    assert [stats[key] for key in ('both_success', 'improved', 'worsened', 'both_fail')] == [
        1, 1, 1, 1,
    ]
    assert stats['transitions'] == [
        {'from': 'reach', 'to': 'grasp', 'count': 1},
        {'from': 'reach', 'to': 'success', 'count': 1},
        {'from': 'success', 'to': 'reach', 'count': 1},
    ]
    assert stats['unpaired'] == [
        {'index': 4, 'reason': 'missing_in_current'},
        {'index': 5, 'reason': 'missing_in_baseline'},
    ]
    if diagnostic:
        assert stats['diagnostic']['n_pairs'] == 4
        assert stats['diagnostic']['success_only_first'] == 1


def test_image_entry_is_included_in_funnel(tmp_path):
    row = _row('image', 1, entry='image', purpose='fixed_diagnostic', n_planned=1)
    task = _task(0, True, diagnostic=True)
    task['block_pos'] = [0, 0, 0]
    _batch(tmp_path, [(row, 'ready', 'completed', [task])])
    _json(tmp_path / 'rows/image/raw.json', {
        'summary': {'mean_steps': 10, 'official_outcome': None},
        'results': [task],
    })

    funnel, = summarize_batch(tmp_path)['funnel']
    assert funnel['row_key'] == 'image'
    assert funnel['episodes'] == 1
    assert funnel['funnel']['grasped'] == funnel['funnel']['task_success'] == 1


def _formal_raw(directory, key, results):
    _json(directory / 'rows' / key / 'raw.json',
          {'summary': {'mean_steps': 10}, 'results': results})


def _combo_task(index, color, success, zone_color=None, stage='reach'):
    task = _task(index, success, stage)
    task['color'] = color
    if zone_color is not None:
        task['zone_color'] = zone_color
    return task


def test_combinations_by_color_and_zone(tmp_path):
    row = _row('image', 1, entry='image', n_planned=5)
    tasks = [
        _combo_task(0, 'red', True, 'blue'),
        _combo_task(1, 'red', False, 'blue', stage='grasp'),
        _combo_task(2, 'red', False, 'blue', stage='reach'),
        _combo_task(3, 'red', True, 'red'),
        _combo_task(4, 'blue', True, 'blue'),
    ]
    _batch(tmp_path, [(row, 'ready', 'completed', tasks)])
    _formal_raw(tmp_path, 'image', tasks)

    item, = summarize_batch(tmp_path)['combinations']
    combos = item['combinations']
    assert item['row_key'] == 'image'
    assert list(combos) == ['blue->blue', 'red->blue', 'red->red']
    assert combos['red->blue'] == {
        'color': 'red', 'zone_color': 'blue', 'same_color': False,
        'episodes': 3, 'successes': 1, 'success_rate': 1 / 3,
        'failure_breakdown': {'grasp': 1, 'reach': 1},
    }
    assert combos['red->red']['same_color'] is True
    assert combos['blue->blue']['failure_breakdown'] == {}


def test_combinations_without_zone_color_are_same_color(tmp_path):
    row = _row('plain', 1, n_planned=3)
    tasks = [_combo_task(0, 'red', True), _combo_task(1, 'red', False),
             _combo_task(2, 'green', True)]
    _batch(tmp_path, [(row, 'ready', 'completed', tasks)])

    item, = summarize_batch(tmp_path)['combinations']
    assert list(item['combinations']) == ['green->green', 'red->red']
    red = item['combinations']['red->red']
    assert (red['zone_color'], red['same_color'], red['episodes'],
            red['successes'], red['success_rate']) == ('red', True, 2, 1, 0.5)
    assert red['failure_breakdown'] == {'reach': 1}


def test_combinations_unavailable_raw(tmp_path):
    _batch(tmp_path, [(_row('no-raw', 1), 'ready', 'completed', []),
                      _completed(_row('ok', 2), 1),
                      (_row('failed', 3), 'ready', 'failed', [_task(0, True)])])
    items = summarize_batch(tmp_path)['combinations']
    assert items[0] == {'row_key': 'no-raw', 'combinations': None,
                        'reason': 'FileNotFoundError'}
    assert [item['row_key'] for item in items] == ['no-raw', 'ok']

    _json(tmp_path / 'rows/no-raw/raw.json',
          {'summary': {'mean_steps': 1}, 'results': []})
    assert summarize_batch(tmp_path)['combinations'][0]['reason'] == 'no_tasks'


def test_write_summary_combinations(tmp_path):
    row = _row('image', 1, entry='image', n_planned=2)
    tasks = [_combo_task(0, 'red', True, 'blue'),
             _combo_task(1, 'red', False, 'blue', stage='grasp')]
    _batch(tmp_path, [(row, 'ready', 'completed', tasks),
                      (_row('no-raw', 2), 'ready', 'completed', [])])
    _formal_raw(tmp_path, 'image', tasks)
    main(['summarize', '--batch-dir', str(tmp_path)])

    rows = _csv(tmp_path / 'figures/combinations.csv')
    assert rows == [{
        'row_key': 'image', 'combination': 'red->blue', 'color': 'red',
        'zone_color': 'blue', 'same_color': 'False', 'episodes': '2',
        'successes': '1', 'success_rate': '0.5',
        'failure_breakdown': '{"grasp": 1}',
    }]
    report = (tmp_path / 'report.md').read_text(encoding='utf-8')
    assert '## 組み合わせ別集計' in report
    assert '| 行 | 組み合わせ | 同色／異色 | 件数 | 成功数 | 成功率 |' in report
    assert '| image | red->blue | 異色 | 2 | 1 | 0.5 |' in report
    assert report.index('## 群別集計') < report.index('## 組み合わせ別集計') \
        < report.index('## 成果物')
    assert '[figures/combinations.csv](figures/combinations.csv)' in report
