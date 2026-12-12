"""合成データを使ってバッチ評価の計画と実行を検証する。"""

from copy import deepcopy
from datetime import datetime, timedelta
import json
import os
from pathlib import Path
import re
import subprocess
from types import SimpleNamespace

import pytest

from so101_rl_env import eval_batch
from so101_rl_env.eval_records import read_json
from so101_rl_env.object_definition_client import ObjectDefinitionError
from so101_rl_env.run_manifest import dataset_content_sha256
from so101_rl_env.task_registry import file_sha256, register_task_set, save_registry, task_id


_FAKE_OBJECT_DEFINITION = {
    'type_id': 'block_cube_40',
    'schema_version': 1,
    'definition_version': 1,
    'normalized_text_sha256': 'a' * 64,
    'repository': '1222-takeshi/robots-unity-sim-public',
    'index_path': 'object_definitions/index.yaml',
}
_FAKE_REPO_COMMIT = 'b' * 40
_FAKE_PROVENANCE = {
    'object_definition': _FAKE_OBJECT_DEFINITION,
    'object_definition_repo_commit': _FAKE_REPO_COMMIT,
}


@pytest.fixture(autouse=True)
def _stub_object_definition_client(monkeypatch):
    def fake_load_resolved_tasks(*, task_path=None, registry_entry=None):
        count = registry_entry['count'] if registry_entry is not None else len(
            read_json(task_path)['tasks'])
        return [{} for _ in range(count)], deepcopy(_FAKE_PROVENANCE)

    monkeypatch.setattr(eval_batch, 'load_resolved_tasks', fake_load_resolved_tasks)
    monkeypatch.setattr(
        eval_batch, 'load_generation_context',
        lambda: SimpleNamespace(provenance=deepcopy(_FAKE_PROVENANCE)),
    )


@pytest.fixture
def batch_inputs(tmp_path):
    tasks = tmp_path / 'tasks.json'
    task = {'color': 'red', 'block_pos': [0.1, 0.2, 0.3]}
    tasks.write_text(json.dumps({'tasks': [task]}))
    registry = {'schema_version': 1, 'task_sets': {}}
    entry = register_task_set(registry, 'fixed', tasks, 42, ['fixed_diagnostic'], 'reg-1')
    registry_path = tmp_path / 'task_sets.json'
    save_registry(registry_path, registry)

    original = tmp_path / 'original'
    checkpoint = tmp_path / 'readiness'
    original.mkdir()
    checkpoint.mkdir()
    original_config = '{"device": "cuda", "horizon": 50}'
    (original / 'config.json').write_text(original_config)
    (checkpoint / 'config.json.as_received').write_text(original_config)
    (checkpoint / 'config.json').write_text('{"device": "cpu", "horizon": 50}')
    for directory in (original, checkpoint):
        (directory / 'weights').write_bytes(b'fixture')

    dataset = tmp_path / 'dataset'
    dataset.mkdir()
    (dataset / 'data').write_bytes(b'fixture')
    row = {
        'row_key': 'ready', 'run_id': 'run-1', 'train_seed': 42, 'step': 100,
        'entry': 'diagnostic', 'purpose': 'fixed_diagnostic', 'task_set_id': 'fixed',
        'checkpoint': str(checkpoint), 'original_checkpoint': str(original),
        'dataset_root': str(dataset), 'dataset_repo_id': 'test/dataset',
        'n_action_steps': 10, 'gate': {'state': 'passed', 'reason': None},
    }
    spec = {'batch_id': 'batch-1', 'registration_ref': 'reg-1', 'rows': [row]}
    return SimpleNamespace(
        spec=spec, row=row, registry=registry, entry=entry, registry_path=registry_path,
        tasks=tasks, task=task, original=original, checkpoint=checkpoint, dataset=dataset,
    )


def test_build_plan(batch_inputs):
    inputs = batch_inputs
    spec_before = deepcopy(inputs.spec)
    ledger = {'datasets': {'dataset': {
        'root': str(inputs.dataset), 'content_sha256': 'registered-digest',
    }}}
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, ledger)
    assert inputs.spec == spec_before
    assert plan['batch_id'] == inputs.spec['batch_id']
    assert plan['registration_ref'] == 'reg-1'
    assert plan['registry'] == {'task_sets_path': None}
    assert datetime.fromisoformat(plan['created_utc']).utcoffset() == timedelta(0)
    row, = plan['rows']
    sha = inputs.entry['sha256']
    assert row['tasks_path'] == str(inputs.tasks)
    assert row['tasks_sha256'] == sha
    assert row['n_planned'] == 1
    assert row['planned_task_ids'] == [task_id(sha, 0)]
    assert row['input_sha256'] == {
        'tasks': sha,
        'checkpoint': dataset_content_sha256(inputs.checkpoint),
        'dataset': 'registered-digest',
        'entry_code': file_sha256(Path(eval_batch.__file__).with_name('diag_act.py')),
    }
    assert row['object_definition'] == _FAKE_OBJECT_DEFINITION
    assert row['object_definition_repo_commit'] == _FAKE_REPO_COMMIT


def test_build_plan_reports_invalid_rows(batch_inputs):
    inputs = batch_inputs
    (inputs.checkpoint / 'weights').write_bytes(b'changed')
    inputs.spec['rows'].extend([
        dict(inputs.row, row_key='unregistered', task_set_id='unknown'),
        dict(inputs.row, row_key='missing', checkpoint=str(inputs.checkpoint / 'missing')),
    ])
    with pytest.raises(ValueError) as error:
        eval_batch.build_plan(inputs.spec, inputs.registry, {})
    message = str(error.value)
    assert 'ready:' in message and 'file_mismatch:weights' in message
    assert 'unregistered:' in message and 'unknown' in message
    assert 'missing:' in message and 'チェックポイント' in message


def test_build_plan_rejects_task_file_mismatch(batch_inputs):
    inputs = batch_inputs
    inputs.tasks.write_text('{"tasks": []}')
    with pytest.raises(ValueError, match='ready:.*count_mismatch'):
        eval_batch.build_plan(inputs.spec, inputs.registry, {})


@pytest.mark.parametrize('gate_state', ['stopped', 'pending'])
def test_build_plan_skips_checkpoint_validation(batch_inputs, gate_state):
    inputs = batch_inputs
    inputs.row.update(
        checkpoint=str(inputs.checkpoint / 'missing'),
        original_checkpoint=str(inputs.original / 'missing'),
        gate={'state': gate_state, 'reason': 'fixture'},
    )
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    row, = plan['rows']
    assert row['input_sha256']['checkpoint'] is None
    assert row['input_sha256']['dataset'] == dataset_content_sha256(inputs.dataset)
    assert row['gate'] == inputs.row['gate']


def test_write_plan(batch_inputs, tmp_path):
    inputs = batch_inputs
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    directory = tmp_path / 'batch'
    path = directory / 'plan.json'
    eval_batch.write_plan(directory, plan)
    inode = path.stat().st_ino
    eval_batch.write_plan(directory, deepcopy(plan))
    assert path.stat().st_ino == inode
    with pytest.raises(ValueError, match='内容が異なります'):
        eval_batch.write_plan(directory, dict(plan, batch_id='other'))
    assert read_json(path) == plan


def test_run_evaluation(batch_inputs, tmp_path, monkeypatch):
    inputs = batch_inputs
    inputs.spec['rows'] = [
        dict(inputs.row, row_key='exit-error'),
        dict(inputs.row, row_key='no-output'),
        dict(inputs.row, row_key='bad-json'),
        dict(inputs.row, row_key='wrong-task'),
        inputs.row,
        dict(inputs.row, row_key='formal', entry='formal', purpose='formal',
             original_checkpoint=None, checkpoint=str(inputs.original), n_action_steps=None),
        dict(inputs.row, row_key='stopped', gate={'state': 'stopped', 'reason': 'fixture'}),
        dict(inputs.row, row_key='pending', gate={'state': 'pending', 'reason': None}),
    ]
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, plan)
    monkeypatch.setenv('PYTHONPATH', 'previous')
    calls = []
    stats_source = {'dataset_root': '/actual/dataset', 'dataset_repo_id': 'actual/repo'}
    provenance = {**stats_source, **deepcopy(_FAKE_PROVENANCE)}
    official_outcome = {'pass': True}

    def runner(command, *, env, stdout, stderr):
        output = Path(command[command.index('--out') + 1])
        row_key = output.parent.name
        calls.append(row_key)
        assert env['PYTHONPATH'] == os.pathsep.join([str(tmp_path), 'previous'])
        assert stderr == subprocess.STDOUT
        assert command[:3] == [
            'test-python', '-m',
            'so101_rl_env.eval_act' if row_key == 'formal' else 'so101_rl_env.diag_act',
        ]
        assert command[command.index('--registry') + 1] == str(inputs.registry_path)
        assert command[command.index('--registry-set') + 1] == 'fixed'
        assert command[command.index('--tasks') + 1] == str(inputs.tasks)
        print('runner output', file=stdout)
        if row_key == 'exit-error':
            return subprocess.CompletedProcess(command, 5)
        if row_key == 'no-output':
            return subprocess.CompletedProcess(command, 0)
        if row_key == 'bad-json':
            output.write_text('{')
            return subprocess.CompletedProcess(command, 0)

        result = {
            'index': 0, 'color': inputs.task['color'], 'success': True,
            'failure_stage': None, 'steps': 4,
        }
        if row_key == 'formal':
            assert '--n-action-steps' not in command
            result['block_pos'] = inputs.task['block_pos']
            data = {
                'summary': {
                    'official_outcome': official_outcome,
                    'provenance': deepcopy(_FAKE_PROVENANCE),
                },
                'results': [result],
            }
        else:
            assert command[command.index('--n-action-steps') + 1] == '10'
            result['object_pos'] = inputs.task['block_pos']
            if row_key == 'wrong-task':
                result['color'] = 'blue'
            data = {
                'provenance': provenance, 'official_outcome': official_outcome,
                'results': [result],
            }
        output.write_text(json.dumps(data))
        return subprocess.CompletedProcess(command, 0)

    kwargs = {
        'python': 'test-python', 'src_dir': tmp_path,
        'registry_path': inputs.registry_path, 'runner': runner,
    }
    assert eval_batch.run_evaluation(batch_dir, **kwargs) == {
        'completed': 2, 'failed': 4, 'already_recorded': 0, 'skipped_gate': 2,
    }
    assert calls == ['exit-error', 'no-output', 'bad-json', 'wrong-task', 'ready', 'formal']
    paths = {row['row_key']: batch_dir / 'rows' / row['row_key'] for row in plan['rows']}
    records = {key: read_json(path / 'eval_record.json') for key, path in paths.items()}
    ready = records['ready']
    assert ready['execution_state'] == 'completed'
    assert ready['observed_task_ids'] == plan['rows'][4]['planned_task_ids']
    assert ready['n_done'] == ready['successes'] == 1
    assert ready['eval_stats_source'] == stats_source
    assert ready['official_outcome'] is None
    assert ready['raw_output_sha256'] == file_sha256(paths['ready'] / 'raw.json')
    assert records['formal']['official_outcome'] == official_outcome
    assert records['formal']['missing'] == ['eval_stats_source: provenance not recorded']
    assert records['exit-error']['exit_code'] == 5
    for key in calls[:4]:
        record = records[key]
        assert record['execution_state'] == 'failed'
        assert record['anomalies']
        log = Path(record['log_path']).read_text()
        assert 'started_utc=' in log and 'runner output' in log and 'ended_utc=' in log
        assert f"exit_code={record['exit_code']}" in log

    assert records['wrong-task']['anomalies'] == ['task_mismatch:0']
    for key in ('bad-json', 'wrong-task'):
        assert (paths[key] / 'raw.json').is_file()
    for key, state in [('stopped', 'excluded'), ('pending', 'not_started')]:
        assert records[key]['execution_state'] == state
        assert list(paths[key].iterdir()) == [paths[key] / 'eval_record.json']

    assert eval_batch.run_evaluation(batch_dir, **kwargs) == {
        'completed': 0, 'failed': 0, 'already_recorded': 8, 'skipped_gate': 0,
    }
    assert len(calls) == 6
    assert {key: read_json(path / 'eval_record.json') for key, path in paths.items()} == records


@pytest.fixture
def interrupted_batch(batch_inputs, tmp_path):
    inputs = batch_inputs
    inputs.spec['rows'].append(dict(inputs.row, row_key='next'))
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, eval_batch.build_plan(inputs.spec, inputs.registry, {}))
    calls = []

    def runner(command, **kwargs):
        output = Path(command[command.index('--out') + 1])
        calls.append(output.parent.name)
        if calls == ['ready', 'next']:
            output.write_text('{')
            raise KeyboardInterrupt
        output.write_text(json.dumps({
            'provenance': _FAKE_PROVENANCE,
            'results': [{
                'index': 0, 'color': inputs.task['color'], 'object_pos': inputs.task['block_pos'],
                'success': True, 'failure_stage': None, 'steps': 4,
            }],
        }))
        return subprocess.CompletedProcess(command, 0)

    kwargs = dict(python='test-python', src_dir=tmp_path, registry_path=inputs.registry_path,
                  runner=runner)
    with pytest.raises(KeyboardInterrupt):
        eval_batch.run_evaluation(batch_dir, **kwargs)
    assert calls == ['ready', 'next']
    ready_record = batch_dir / 'rows' / 'ready' / 'eval_record.json'
    next_record = batch_dir / 'rows' / 'next' / 'eval_record.json'
    assert read_json(ready_record)['execution_state'] == 'completed'
    assert not next_record.exists()
    assert not next_record.with_name('.raw.json.tmp').exists()
    assert next_record.with_name('run.log').is_file()
    return SimpleNamespace(
        directory=batch_dir, kwargs=kwargs, calls=calls,
        ready_record=ready_record, next_record=next_record,
    )


def test_run_evaluation_resumes_interrupted_batch(interrupted_batch):
    batch = interrupted_batch
    moved_dir = batch.directory.rename(batch.directory.with_name('moved'))
    assert eval_batch.run_evaluation(moved_dir, **batch.kwargs) == {
        'completed': 1, 'failed': 0, 'already_recorded': 1, 'skipped_gate': 0,
    }
    assert batch.calls == ['ready', 'next', 'next']
    next_dir = moved_dir / 'rows' / 'next'
    assert read_json(next_dir / 'eval_record.json')['execution_state'] == 'completed'
    assert (next_dir / 'run.log').read_text().count('started_utc=') == 2


@pytest.mark.parametrize(('mutation', 'value', 'reason'), [
    ('record', '{', 'eval_record.json'),
    ('record', '[]', 'eval_record.json'),
    ('input_sha256', {}, 'input_sha256'),
    ('batch_id', 'other-batch', 'batch_id'),
    ('planned_task_ids', [], 'planned_task_ids'),
    ('anomalies', ['fixture'], 'anomalies'),
    ('exit_code', False, 'exit_code'),
    ('n_done', 0, 'n_done'),
    ('observed_task_ids', [], 'observed_task_ids'),
    ('successes', True, 'successes'),
    ('raw_output_sha256', None, 'raw_output_sha256'),
    ('raw_output_sha256', 1, 'raw_output_sha256'),
    ('raw', 'tampered', 'raw.json'),
    ('raw', None, 'raw.json'),
    ('execution_state', 'unknown', 'execution_state'),
    ('execution_state', 'failed', 'anomalies'),
])
def test_run_evaluation_rejects_invalid_record(
        interrupted_batch, monkeypatch, mutation, value, reason):
    batch = interrupted_batch
    if mutation == 'record':
        batch.ready_record.write_text(value)
    elif mutation == 'raw':
        raw_path = batch.ready_record.with_name('raw.json')
        if value is None:
            raw_path.unlink()
        else:
            raw_path.write_text(value)
    else:
        record = read_json(batch.ready_record)
        record[mutation] = value
        batch.ready_record.write_text(json.dumps(record))

    def unexpected_runner(*args, **kwargs):
        pytest.fail('runner must not be called on record mismatch')

    def unexpected_context():
        pytest.fail('load_generation_context must not be called on record mismatch')

    batch.kwargs['runner'] = unexpected_runner
    monkeypatch.setattr(eval_batch, 'load_generation_context', unexpected_context)
    with pytest.raises(ValueError, match=f'ready: .*{re.escape(reason)}'):
        eval_batch.run_evaluation(batch.directory, **batch.kwargs)
    assert not batch.next_record.exists()


def test_image_entry_runs_and_records_formal_shaped_output(batch_inputs, tmp_path):
    inputs = batch_inputs
    inputs.row.update(entry='image', original_checkpoint=None,
                      checkpoint=str(inputs.original), n_action_steps=None)
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    row, = plan['rows']
    assert row['input_sha256']['entry_code'] == file_sha256(
        Path(eval_batch.__file__).with_name('eval_vla.py'))
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, plan)

    def runner(command, **kwargs):
        assert command[:3] == ['test-python', '-m', 'so101_rl_env.eval_vla']
        assert '--n-action-steps' not in command
        output = Path(command[command.index('--out') + 1])
        output.write_text(json.dumps({
            'summary': {
                'official_outcome': None,
                'provenance': deepcopy(_FAKE_PROVENANCE),
            },
            'results': [dict(inputs.task, index=0, success=True,
                             failure_stage=None, steps=4)],
        }))
        return subprocess.CompletedProcess(command, 0)

    counts = eval_batch.run_evaluation(
        batch_dir, python='test-python', src_dir=tmp_path,
        registry_path=inputs.registry_path, runner=runner)
    assert counts['completed'] == 1
    record = read_json(batch_dir / 'rows' / row['row_key'] / 'eval_record.json')
    assert record['execution_state'] == 'completed'
    assert record['n_done'] == record['successes'] == 1
    assert record['official_outcome'] is None


def test_build_plan_resolves_each_task_set_once_and_aggregates_errors(batch_inputs, monkeypatch):
    inputs = batch_inputs
    inputs.spec['rows'].append(dict(inputs.row, row_key='ready-2'))
    calls = []

    def spy_loader(*, task_path=None, registry_entry=None):
        calls.append((str(task_path), registry_entry))
        return [{}], deepcopy(_FAKE_PROVENANCE)

    monkeypatch.setattr(eval_batch, 'load_resolved_tasks', spy_loader)
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    assert len(calls) == 1
    assert len(plan['rows']) == 2
    assert all(r['object_definition'] == _FAKE_OBJECT_DEFINITION for r in plan['rows'])

    def failing_loader(*, task_path=None, registry_entry=None):
        calls.append((str(task_path), registry_entry))
        raise ObjectDefinitionError('invalid task row')

    calls.clear()
    monkeypatch.setattr(eval_batch, 'load_resolved_tasks', failing_loader)
    with pytest.raises(ValueError) as exc:
        eval_batch.build_plan(inputs.spec, inputs.registry, {})
    assert len(calls) == 1
    assert 'ready: invalid task row' in str(exc.value)
    assert 'ready-2: invalid task row' in str(exc.value)


def test_build_plan_rejects_resolved_count_mismatch(batch_inputs, monkeypatch):
    inputs = batch_inputs
    monkeypatch.setattr(
        eval_batch, 'load_resolved_tasks',
        lambda **kwargs: ([{}, {}], deepcopy(_FAKE_PROVENANCE)),
    )
    with pytest.raises(ValueError, match='解決済み件数'):
        eval_batch.build_plan(inputs.spec, inputs.registry, {})


@pytest.mark.parametrize(
    'mutation', ['missing_def', 'missing_commit', 'wrong_def', 'wrong_commit'],
)
def test_run_evaluation_preflight_rejects_plan_provenance_issues(
        batch_inputs, tmp_path, mutation):
    inputs = batch_inputs
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    row = plan['rows'][0]
    if mutation == 'missing_def':
        del row['object_definition']
    elif mutation == 'missing_commit':
        del row['object_definition_repo_commit']
    elif mutation == 'wrong_def':
        row['object_definition']['normalized_text_sha256'] = 'f' * 64
    elif mutation == 'wrong_commit':
        row['object_definition_repo_commit'] = '0' * 40
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, plan)

    def unexpected_runner(*args, **kwargs):
        pytest.fail('runner must not be called on preflight mismatch')

    with pytest.raises(ValueError, match='ready:'):
        eval_batch.run_evaluation(
            batch_dir, python='test-python', src_dir=tmp_path,
            registry_path=inputs.registry_path, runner=unexpected_runner,
        )
    assert not (batch_dir / 'rows' / 'ready' / 'eval_record.json').exists()


def test_run_evaluation_skips_context_check_when_no_runnable_rows(
        batch_inputs, tmp_path, monkeypatch):
    inputs = batch_inputs
    inputs.spec['rows'] = [
        dict(inputs.row, row_key='stopped', gate={'state': 'stopped', 'reason': 'fixture'}),
        dict(inputs.row, row_key='pending', gate={'state': 'pending', 'reason': None}),
    ]
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, plan)

    def fail_context():
        pytest.fail('load_generation_context must not be called when no rows are runnable')

    monkeypatch.setattr(eval_batch, 'load_generation_context', fail_context)
    counts = eval_batch.run_evaluation(
        batch_dir, python='test-python', src_dir=tmp_path,
        registry_path=inputs.registry_path,
    )
    assert counts == {'completed': 0, 'failed': 0, 'already_recorded': 0, 'skipped_gate': 2}
    # 全行記録済みでもコンテキスト確認を呼ばずに読み直せること。
    counts_again = eval_batch.run_evaluation(
        batch_dir, python='test-python', src_dir=tmp_path,
        registry_path=inputs.registry_path,
    )
    assert counts_again == {'completed': 0, 'failed': 0, 'already_recorded': 2, 'skipped_gate': 0}


@pytest.mark.parametrize('entry_kind', ['formal', 'image', 'diagnostic'])
@pytest.mark.parametrize('problem', ['missing', 'wrong_def', 'wrong_commit'])
def test_run_evaluation_marks_failed_on_child_provenance_mismatch(
        batch_inputs, tmp_path, entry_kind, problem):
    inputs = batch_inputs
    inputs.row.update(
        entry=entry_kind,
        purpose='formal' if entry_kind == 'formal' else 'fixed_diagnostic',
        original_checkpoint=None,
        checkpoint=str(inputs.original),
        n_action_steps=10 if entry_kind == 'diagnostic' else None,
    )
    plan = eval_batch.build_plan(inputs.spec, inputs.registry, {})
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, plan)

    child_prov = deepcopy(_FAKE_PROVENANCE)
    if problem == 'missing':
        child_prov = None
    elif problem == 'wrong_def':
        child_prov['object_definition']['type_id'] = 'other_block'
    elif problem == 'wrong_commit':
        child_prov['object_definition_repo_commit'] = '9' * 40

    def runner(command, **kwargs):
        output = Path(command[command.index('--out') + 1])
        res = {
            'index': 0, 'color': inputs.task['color'], 'success': True,
            'failure_stage': None, 'steps': 4,
        }
        if entry_kind in {'formal', 'image'}:
            res['block_pos'] = inputs.task['block_pos']
            summary = {'official_outcome': None}
            if child_prov is not None:
                summary['provenance'] = child_prov
            data = {'summary': summary, 'results': [res]}
        else:
            res['object_pos'] = inputs.task['block_pos']
            data = {'results': [res]}
            if child_prov is not None:
                data['provenance'] = child_prov
        output.write_text(json.dumps(data))
        return subprocess.CompletedProcess(command, 0)

    counts = eval_batch.run_evaluation(
        batch_dir, python='test-python', src_dir=tmp_path,
        registry_path=inputs.registry_path, runner=runner,
    )
    assert counts['completed'] == 0
    assert counts['failed'] == 1
    record = read_json(batch_dir / 'rows' / inputs.row['row_key'] / 'eval_record.json')
    assert record['execution_state'] == 'failed'
    assert record['anomalies']
