"""タスク行ごとの template_id の保持と eval_vla での利用のテスト。"""

import json

import numpy as np
import pytest

from so101_rl_env import eval_vla
from so101_rl_env.pickplace import tasks_from_jsonable, tasks_to_jsonable
from so101_rl_env.task_registry import (
    load_registry,
    load_task_rows,
    register_task_set,
    verify_task_file,
)
from so101_rl_env.task_templates import TEMPLATE_IDS, instruction_text


def _write_tasks(path, rows):
    path.write_text(json.dumps({'tasks': rows}), encoding='utf-8')
    return path


def test_pickplace_roundtrip_keeps_template_id():
    rows = [{'block_pos': [0.1, 0.2, 0.3], 'color': 'red', 'template_id': 'eval_e1'}]
    assert tasks_to_jsonable(tasks_from_jsonable(rows)) == rows


def test_pickplace_roundtrip_without_template_id_adds_no_key():
    rows = [{'block_pos': [0.1, 0.2, 0.3], 'color': 'red'},
            {'block_pos': [0.0, 0.0, 0.0], 'color': 'blue', 'zone_color': 'red'}]
    tasks = tasks_from_jsonable(rows)
    assert all('template_id' not in task for task in tasks)
    assert tasks_to_jsonable(tasks) == rows


def test_registry_keeps_template_id_through_parse_register_verify(tmp_path):
    rows = [{'color': 'red', 'block_pos': [0, 0, 1], 'template_id': 'eval_e1'},
            {'color': 'red', 'block_pos': [0, 0, 1], 'template_id': 'eval_e2'},
            {'color': 'blue', 'block_pos': [1, 0, 1]}]
    path = _write_tasks(tmp_path / 'tasks.json', rows)
    parsed = load_task_rows(path)
    assert [row.get('template_id') for row in parsed] == ['eval_e1', 'eval_e2', None]
    assert 'template_id' not in parsed[2]

    registry = load_registry(tmp_path / 'registry.json')
    entry = register_task_set(registry, 'eval', path, 1, ['評価'], 'ref')
    assert entry['rows'] == parsed
    assert verify_task_file(path, entry)['ok']


def test_registry_rejects_non_string_template_id(tmp_path):
    path = _write_tasks(tmp_path / 't.json', [
        {'color': 'red', 'block_pos': [0, 0, 1], 'template_id': 3}])
    with pytest.raises(ValueError, match='template_id'):
        load_task_rows(path)


def test_rows_differing_only_in_template_id_are_distinct(tmp_path):
    base = [{'color': 'red', 'block_pos': [0, 0, 1], 'template_id': 'eval_e1'},
            {'color': 'red', 'block_pos': [0, 0, 1], 'template_id': 'eval_e2'}]
    path = _write_tasks(tmp_path / 'a.json', base)
    registry = load_registry(tmp_path / 'registry.json')
    entry = register_task_set(registry, 'eval', path, 1, ['評価'], 'ref')

    same = _write_tasks(tmp_path / 'b.json', [dict(base[0]), dict(base[0])])
    result = verify_task_file(same, entry)
    assert not result['ok']
    assert 'duplicate_rows' in result['reasons']

    swapped = _write_tasks(tmp_path / 'c.json', list(reversed(base)))
    assert verify_task_file(swapped, entry)['reasons'] == ['order_mismatch']


def test_effective_template_prefers_row_then_default():
    assert eval_vla._effective_template_id({'color': 'red', 'template_id': 'eval_e2'},
                                           'train_p1') == 'eval_e2'
    assert eval_vla._effective_template_id({'color': 'red'}, 'train_p1') == 'train_p1'


@pytest.mark.parametrize('template_id', ['eval_e1', 'eval_e2'])
def test_eval_templates_build_distinct_instructions(template_id):
    task = {'color': 'red', 'zone_color': 'red', 'block_pos': np.zeros(3),
            'template_id': template_id}
    effective = eval_vla._effective_template_id(task, 'base')
    text = eval_vla._task_instruction(task, effective, 'ja')
    assert text == instruction_text(task, template_id, 'ja')
    assert text != eval_vla._task_instruction(task, 'base', 'ja')


def test_check_template_ids_accepts_known_and_default():
    eval_vla._check_template_ids(
        [{'color': 'red', 'template_id': t} for t in TEMPLATE_IDS] + [{'color': 'red'}],
        'base')


def test_check_template_ids_rejects_unknown_row_id():
    with pytest.raises(SystemExit, match='unknown_template_id.*bogus'):
        eval_vla._check_template_ids(
            [{'color': 'red'}, {'color': 'red', 'template_id': 'bogus'}], 'base')


def test_main_stops_before_policy_load_on_unknown_template_id(tmp_path, monkeypatch):
    pytest.importorskip('lerobot')
    pytest.importorskip('transformers')
    tasks = _write_tasks(tmp_path / 'tasks.json', [
        {'color': 'red', 'block_pos': [0.1, 0.1, 0.02], 'template_id': 'bogus'}])

    def _fail(*args, **kwargs):
        raise AssertionError('policy must not be loaded')

    monkeypatch.setattr(eval_vla, '_load_policy', _fail)
    with pytest.raises(SystemExit, match='unknown_template_id'):
        eval_vla.main(['--checkpoint', 'x', '--tasks', str(tasks),
                       '--out', str(tmp_path / 'out.json')])
