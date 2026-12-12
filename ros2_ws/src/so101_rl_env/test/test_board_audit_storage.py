"""合成設定で盤面監査記録の保存・読み戻し・集計を確かめる。"""

import inspect
import json

import pytest

from so101_rl_env import board_audit_storage as storage


def _child(instruction='to-blue', episode='e1', **patch):
    row = {
        'instruction_id': instruction, 'template_id': 'train_p1',
        'started': True, 'success': True, 'terminal_state': 'done',
        'released': True, 'verified': True,
        'not_attempted_reason_code': None, 'episode_id': episode,
    }
    return {**row, **patch}


def _record(candidate='c1', children=None, **patch):
    children = [_child()] if children is None else children
    row = {
        'candidate_id': candidate, 'group_id': f'g-{candidate}',
        'retry_number': 0,
        'allowed_instruction_ids': [r['instruction_id'] for r in children],
        'instructions': children, 'outcome': 'adopted',
        'rejection_reason_code': None,
        'episode_ids': [r['episode_id'] for r in children
                        if r['episode_id'] is not None],
    }
    return {**row, **patch}


def _records():
    skipped = _child(
        'to-red', None, started=False, success=None, terminal_state=None,
        released=None, verified=None,
        not_attempted_reason_code='board_aborted')
    return [
        _record('c1', [_child(), _child('to-red', 'e2')]),
        _record('c2', [_child('to-blue', 'e3', success=False,
                               terminal_state='timeout', released=False),
                       skipped],
                outcome='rejected', rejection_reason_code='teacher_failed',
                retry_number=3),
        # 全成功でも設定内の理由があれば棄却として集計される。
        _record('c3', [_child('only', None)], outcome='rejected',
                rejection_reason_code='teacher_failed'),
    ]


def _config():
    return {
        'allowed_template_ids': ['base', 'train_p1'],
        'terminal_states': ['done', 'timeout', 'unused_state'],
        'rejection_reason_codes': ['teacher_failed', 'quota_full'],
        'not_attempted_reason_codes': ['board_aborted', 'not_scheduled'],
    }


def test_round_trip_preserves_order_and_records(tmp_path):
    path = tmp_path / 'audit.json'
    records = _records()
    storage.save_board_audit(path, iter(records), **_config())
    assert storage.load_board_audit(path, **_config()) == records
    envelope = json.loads(path.read_text(encoding='utf-8'))
    assert envelope == {'schema_version': 1, 'records': records}


def test_empty_records_round_trip_and_summarize(tmp_path):
    path = tmp_path / 'audit.json'
    storage.save_board_audit(path, [], **_config())
    assert storage.load_board_audit(path, **_config()) == []
    summary = storage.summarize_board_audit([], **_config())
    assert (summary['boards'], summary['adopted'], summary['rejected'],
            summary['episodes']) == (0, 0, 0, 0)
    assert not any(summary['instructions'].values())
    assert summary['rejection_reason_counts'] == {
        'teacher_failed': 0, 'quota_full': 0}


def test_summary_counts_boards_instructions_and_codes():
    summary = storage.summarize_board_audit(
        _records(), **{k: iter(v) for k, v in _config().items()})
    assert summary == {
        'boards': 3, 'adopted': 1, 'rejected': 2, 'episodes': 3, 'adopted_episodes': 2,
        'instructions': {'total': 5, 'started': 4, 'not_attempted': 1,
                         'successful': 3, 'unsuccessful': 1},
        'rejection_reason_counts': {'teacher_failed': 2, 'quota_full': 0},
        'not_attempted_reason_counts': {'board_aborted': 1,
                                        'not_scheduled': 0},
        'terminal_state_counts': {'done': 3, 'timeout': 1,
                                  'unused_state': 0},
    }
    # 設定順を保つ（0件のコードも落とさない）。
    assert list(summary['terminal_state_counts']) == [
        'done', 'timeout', 'unused_state']


def test_save_refuses_existing_file_without_changing_it(tmp_path):
    path = tmp_path / 'audit.json'
    path.write_bytes(b'keep')
    with pytest.raises(FileExistsError):
        storage.save_board_audit(path, _records(), **_config())
    assert path.read_bytes() == b'keep'


def test_invalid_records_create_no_file_and_no_summary(tmp_path):
    records = _records()
    records[0]['rejection_reason_code'] = 'teacher_failed'
    path = tmp_path / 'audit.json'
    with pytest.raises(ValueError):
        storage.save_board_audit(path, records, **_config())
    assert not path.exists()
    with pytest.raises(ValueError):
        storage.summarize_board_audit(records, **_config())


@pytest.mark.parametrize('content', [
    '{"schema_version":1,"schema_version":1,"records":[]}',
    '{"schema_version":1,"records":[],"extra":1}',
    '{"records":[]}',
    '{"schema_version":1}',
    '{"schema_version":2,"records":[]}',
    '{"schema_version":true,"records":[]}',
    '{"schema_version":1.0,"records":[]}',
    '{"schema_version":1,"records":{}}',
    '[]',
    'not json',
])
def test_load_rejects_malformed_envelopes(tmp_path, content):
    path = tmp_path / 'audit.json'
    path.write_text(content, encoding='utf-8')
    with pytest.raises(ValueError):
        storage.load_board_audit(path, **_config())


def test_load_revalidates_tampered_and_mismatched_records(tmp_path):
    path = tmp_path / 'audit.json'
    storage.save_board_audit(path, _records(), **_config())
    # 保存時と違う理由コード集合では読み戻せない。
    config = _config()
    config['rejection_reason_codes'] = ['quota_full']
    with pytest.raises(ValueError):
        storage.load_board_audit(path, **config)
    data = json.loads(path.read_text(encoding='utf-8'))
    data['records'][1]['candidate_id'] = 'c1'  # 二重計上への改変
    path.write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError):
        storage.load_board_audit(path, **_config())


@pytest.mark.parametrize('function', [
    storage.save_board_audit, storage.load_board_audit,
    storage.summarize_board_audit])
@pytest.mark.parametrize('missing', list(_config()))
def test_configuration_has_no_defaults(function, missing):
    parameters = inspect.signature(function).parameters
    assert parameters[missing].default is inspect.Parameter.empty
    assert parameters[missing].kind is inspect.Parameter.KEYWORD_ONLY


def test_duplicate_configuration_codes_are_rejected():
    config = _config()
    config['terminal_states'] = ['done', 'done']
    with pytest.raises(ValueError):
        storage.summarize_board_audit([], **config)


def test_load_rejects_nested_duplicate_keys_and_non_finite(tmp_path):
    # 重複キーがなければ妥当な内容で、厳密JSON層自体の拒否を確かめる。
    path = tmp_path / 'audit.json'
    storage.save_board_audit(path, _records(), **_config())
    valid = path.read_text(encoding='utf-8')
    for content, message in [
            (valid.replace('"candidate_id":"c1"',
                           '"candidate_id":"c1","candidate_id":"c1"', 1),
             '重複'),
            (valid.replace('"success":true',
                           '"success":true,"success":true', 1), '重複'),
            ('{"schema_version":NaN,"records":[]}', '非有限'),
            ('{"schema_version":Infinity,"records":[]}', '非有限'),
            ('{"schema_version":1e999,"records":[]}', '非有限')]:
        path.write_text(content, encoding='utf-8')
        with pytest.raises(ValueError, match=message):
            storage.load_board_audit(path, **_config())


def test_saved_bytes_do_not_depend_on_input_key_order(tmp_path):
    records = _records()
    reversed_records = [
        dict(reversed(list(r.items()))) for r in records]
    paths = [tmp_path / 'a.json', tmp_path / 'b.json']
    storage.save_board_audit(paths[0], records, **_config())
    storage.save_board_audit(paths[1], reversed_records, **_config())
    assert paths[0].read_bytes() == paths[1].read_bytes()
