import json

import pytest

from so101_rl_env.eval_records import (
    build_eval_record, normalize_diagnostic_output, normalize_formal_output,
    read_json, verify_row_output,
)
from so101_rl_env.task_registry import load_task_rows


@pytest.fixture
def tasks():
    return [
        {'index': 0, 'color': 'red', 'block_pos': [0.1, 0.2, 0.3],
         'success': True, 'failure_stage': None, 'steps': 30},
        {'index': 1, 'color': 'blue', 'block_pos': [0.2, 0.3, 0.4],
         'success': False, 'failure_stage': 'grasp', 'steps': 150},
    ]


def test_normalize_formal_output(tmp_path, tasks):
    path = tmp_path / 'formal.json'
    summary = {'provenance': {'purpose': 'formal'},
               'official_outcome': {'pass': False}}
    path.write_text(json.dumps({
        'summary': summary,
        'results': [dict(task, attached=True) for task in tasks],
    }), encoding='utf-8')

    data = read_json(path)
    assert normalize_formal_output(data) == {
        'kind': 'formal', 'summary': summary, 'tasks': tasks,
        'provenance': summary['provenance'],
        'official_outcome': summary['official_outcome'],
    }
    legacy = normalize_formal_output(dict(data, summary={}))
    assert legacy['provenance'] is None
    assert legacy['official_outcome'] is None


def test_normalize_diagnostic_output(tmp_path, tasks):
    results = []
    for task in tasks:
        result = dict(task, trace={'dist': [0.1]})
        result['object_pos'] = result.pop('block_pos')
        results.append(result)
    path = tmp_path / 'diagnostic.json'
    path.write_text(json.dumps({'results': results}), encoding='utf-8')

    data = read_json(path)
    expected = {'kind': 'diagnostic', 'tasks': tasks}
    assert normalize_diagnostic_output(data) == expected
    assert normalize_diagnostic_output(data, funnel={}) == dict(expected, funnel={})


def test_verify_registered_output(tmp_path, tasks):
    path = tmp_path / 'tasks.json'
    path.write_text(json.dumps({'tasks': tasks}), encoding='utf-8')
    rows = load_task_rows(path)
    assert verify_row_output(tasks, expected_count=2, registered_rows=rows,
                             set_sha256='abc') == {
        'ok': True, 'reasons': [], 'observed_task_ids': ['abc:0', 'abc:1'],
        'successes': 1,
    }

    mismatched = [dict(tasks[0], color='green'),
                  dict(tasks[1], block_pos=[0.2, 0.3, 0.41])]
    assert verify_row_output(mismatched, expected_count=2,
                             registered_rows=rows) == {
        'ok': False, 'reasons': ['task_mismatch:0', 'task_mismatch:1'],
        'observed_task_ids': [], 'successes': 1,
    }


@pytest.mark.parametrize(('indices', 'reasons'), [
    ([0], ['count_mismatch']),
    ([0, 0], ['index_disorder', 'duplicate_index']),
    ([1, 0], ['index_disorder']),
    ([0, 2], ['index_disorder']),
])
def test_verify_invalid_indices(tasks, indices, reasons):
    results = [dict(task, index=index) for task, index in zip(tasks, indices)]
    actual = verify_row_output(results, expected_count=2)
    assert actual['ok'] is False
    assert actual['reasons'] == reasons


def test_build_eval_record():
    fields = {
        'batch_id': 'batch', 'row_key': 'row', 'run_id': 'run', 'step': 123,
        'purpose': 'fixed_diagnostic', 'registration_ref': None,
        'task_set_id': 'fixed', 'input_sha256': 'abc',
        'planned_task_ids': ['abc:0'], 'observed_task_ids': None,
        'eval_stats_source': None, 'gate_state': 'ready',
        'execution_state': 'failed', 'exit_code': 1, 'started_utc': None,
        'ended_utc': None, 'wall_time_s': None, 'raw_output_path': None,
        'raw_output_sha256': None, 'log_path': 'run.log', 'n_done': None,
        'successes': None, 'official_outcome': None, 'missing': [], 'anomalies': [],
    }
    assert build_eval_record(**fields) == fields


@pytest.mark.parametrize('normalize, position_key', [
    (normalize_formal_output, 'block_pos'),
    (normalize_diagnostic_output, 'object_pos'),
])
def test_normalize_keeps_zone_color(tasks, normalize, position_key):
    results = []
    for task in tasks:
        result = dict(task, zone_color='green')
        result[position_key] = result.pop('block_pos')
        results.append(result)
    output = normalize({'results': results, 'summary': {}})
    assert output['tasks'] == [dict(task, zone_color='green')
                               for task in tasks]


def _verify_zone(tmp_path, row_zone, task_zone):
    row = {'color': 'red', 'block_pos': [0.1, 0.2, 0.3]}
    task = dict(row, index=0, success=True)
    if row_zone is not None:
        row['zone_color'] = row_zone
    if task_zone is not None:
        task['zone_color'] = task_zone
    path = tmp_path / 'tasks.json'
    path.write_text(json.dumps({'tasks': [row]}), encoding='utf-8')
    return verify_row_output([task], expected_count=1,
                             registered_rows=load_task_rows(path))['reasons']


@pytest.mark.parametrize('row_zone, task_zone, ok', [
    ('blue', 'blue', True),
    ('blue', 'green', False),
    ('blue', None, False),
    ('red', None, False),
    (None, None, True),
    (None, 'red', True),
    (None, 'blue', False),
])
def test_verify_zone_color(tmp_path, row_zone, task_zone, ok):
    assert _verify_zone(tmp_path, row_zone, task_zone) == (
        [] if ok else ['task_mismatch:0'])
