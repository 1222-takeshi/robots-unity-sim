"""合成タスク JSON を用いた評価タスク台帳のテスト。"""

import hashlib
import json

import pytest

from so101_rl_env.task_registry import (
    file_sha256,
    load_registry,
    load_task_rows,
    main,
    register_task_set,
    save_registry,
    task_id,
    verify_task_file,
)


def _write_tasks(path, rows):
    path.write_text(json.dumps({'tasks': rows}), encoding='utf-8')
    return path


def _register(registry, path):
    return register_task_set(registry, 'eval', path, 42, ['評価'], 'test-ref')


@pytest.fixture
def registered_tasks(tmp_path):
    rows = [{'color': 'red', 'block_pos': [index, 0, 1]} for index in range(50)]
    path = _write_tasks(tmp_path / 'tasks.json', rows)
    registry = load_registry(tmp_path / 'registry.json')
    entry = _register(registry, path)
    return path, registry, entry


def test_register_and_verify(registered_tasks, tmp_path):
    path, registry, entry = registered_tasks
    registry_path = tmp_path / 'registry.json'
    save_registry(registry_path, registry)
    restored = load_registry(registry_path)
    sha256 = hashlib.sha256(path.read_bytes()).hexdigest()

    assert file_sha256(path) == sha256
    assert restored == {'schema_version': 1, 'task_sets': {'eval': entry}}
    assert entry == {
        'seed': 42, 'count': 50, 'sha256': sha256, 'source_path': str(path),
        'purposes': ['評価'], 'registration_ref': 'test-ref',
        'rows': load_task_rows(path),
    }
    assert all(type(value) is float for row in entry['rows']
               for value in row['block_pos'])
    assert verify_task_file(path, restored['task_sets']['eval']) == {
        'ok': True, 'reasons': [], 'observed_sha256': sha256, 'observed_count': 50,
    }


def test_task_id():
    sha256 = 'a' * 64
    assert task_id(sha256, 0) == sha256 + ':0'
    assert task_id(sha256, 49) == sha256 + ':49'


@pytest.mark.parametrize('change, reasons', [
    ('truncated', ['count_mismatch']),
    ('reordered', ['order_mismatch']),
    ('duplicate', ['duplicate_rows']),
    ('extra_duplicate', ['count_mismatch', 'duplicate_rows']),
    ('different', ['set_mismatch']),
])
def test_verify_mismatch(registered_tasks, tmp_path, change, reasons):
    _, _, entry = registered_tasks
    rows = entry['rows'].copy()
    if change == 'truncated':
        rows = rows[:-1]
    elif change == 'reordered':
        rows[0], rows[1] = rows[1], rows[0]
    elif change == 'duplicate':
        rows[-1] = rows[0]
    elif change == 'extra_duplicate':
        rows.append(rows[0])
    else:
        rows[-1] = {'color': 'blue', 'block_pos': [49, 0, 1]}
    path = _write_tasks(tmp_path / 'candidate.json', rows)

    assert verify_task_file(path, entry) == {
        'ok': False, 'reasons': reasons, 'observed_sha256': file_sha256(path),
        'observed_count': len(rows),
    }


def test_reregister_same_content(registered_tasks, tmp_path):
    path, registry, entry = registered_tasks
    copy = tmp_path / 'copy.json'
    copy.write_bytes(path.read_bytes())

    assert _register(registry, path) is entry
    assert _register(registry, copy) is entry
    assert registry['task_sets'] == {'eval': entry}


def test_reregister_different_content(registered_tasks, tmp_path):
    _, registry, entry = registered_tasks
    path = _write_tasks(tmp_path / 'other.json', entry['rows'][:-1])

    with pytest.raises(ValueError, match='登録済み'):
        _register(registry, path)
    assert registry['task_sets']['eval'] is entry


@pytest.mark.parametrize('data', [
    {},
    {'tasks': {}},
    {'tasks': [{'block_pos': [0, 1, 2]}]},
    {'tasks': [{'color': 'red'}]},
    {'tasks': [{'color': 'red', 'block_pos': [0, 1]}]},
    {'tasks': [{'color': 'red', 'block_pos': [0, 1, 2, 3]}]},
    {'tasks': [{'color': 'red', 'block_pos': [0, 1, None]}]},
])
def test_load_task_rows_invalid_format(tmp_path, data):
    path = tmp_path / 'invalid.json'
    path.write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError):
        load_task_rows(path)


def test_cli(tmp_path, capsys):
    rows = [{'color': 'red', 'block_pos': [0, 1, 2]}]
    path = _write_tasks(tmp_path / 'tasks.json', rows)
    options = ['--registry', str(tmp_path / 'registry.json'),
               '--set-id', 'eval', '--tasks', str(path)]

    assert main(['register', *options, '--seed', '42', '--purpose', '評価',
                 '--purpose', '回帰', '--registration-ref', 'test-ref']) == 0
    assert json.loads(capsys.readouterr().out)['purposes'] == ['評価', '回帰']
    assert main(['verify', *options]) == 0
    assert json.loads(capsys.readouterr().out)['ok'] is True

    _write_tasks(path, [])
    assert main(['verify', *options]) == 1
    assert json.loads(capsys.readouterr().out)['reasons'] == ['count_mismatch']


def test_rows_keep_zone_color_only_when_present(tmp_path):
    rows = [{'color': 'red', 'zone_color': 'blue', 'block_pos': [0, 1, 2]},
            {'color': 'red', 'block_pos': [1, 1, 2]}]
    path = _write_tasks(tmp_path / 'tasks.json', rows)

    assert load_task_rows(path) == [
        {'color': 'red', 'block_pos': [0.0, 1.0, 2.0], 'zone_color': 'blue'},
        {'color': 'red', 'block_pos': [1.0, 1.0, 2.0]},
    ]


@pytest.mark.parametrize('change, reasons', [
    ('zone', ['set_mismatch']),
    ('dropped', ['set_mismatch']),
    ('reordered', ['order_mismatch']),
])
def test_verify_zone_color_mismatch(tmp_path, change, reasons):
    rows = [{'color': 'red', 'zone_color': zone, 'block_pos': [index, 0, 1]}
            for index, zone in enumerate(('red', 'green', 'blue'))]
    path = _write_tasks(tmp_path / 'tasks.json', rows)
    entry = _register(load_registry(tmp_path / 'registry.json'), path)
    candidate = [dict(row) for row in rows]
    if change == 'zone':
        candidate[0]['zone_color'] = 'yellow'
    elif change == 'dropped':
        del candidate[0]['zone_color']
    else:
        candidate.reverse()
    result = verify_task_file(
        _write_tasks(tmp_path / 'candidate.json', candidate), entry)

    assert result['reasons'] == reasons


@pytest.mark.parametrize('zone_color', [None, 3])
def test_load_task_rows_invalid_zone_color(tmp_path, zone_color):
    path = _write_tasks(tmp_path / 'invalid.json', [
        {'color': 'red', 'zone_color': zone_color, 'block_pos': [0, 1, 2]}])
    with pytest.raises(ValueError, match='zone_color'):
        load_task_rows(path)
