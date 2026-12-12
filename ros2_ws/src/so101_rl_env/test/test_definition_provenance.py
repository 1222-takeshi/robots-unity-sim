"""型式定義来歴の必須化を、実在の型式・台帳を含まない合成記録で検証する。"""

from copy import deepcopy
import json

import pytest

from so101_rl_env.definition_provenance import (
    check_ledger_definition_provenance)

_DEFINITION = {'type_id': 'synthetic_type', 'schema_version': 3,
               'definition_version': 'v2',
               'normalized_text_sha256': 'ab' * 32,
               'repository': 'synthetic/repo',
               'index_path': 'definitions/index.yaml'}
_EXPECTED = {'object_definition': _DEFINITION,
             'object_definition_repo_commit': 'cd' * 20}


def _record(**overrides):
    record = {**deepcopy(_EXPECTED), 'sha256': 'ef' * 32, 'count': 2}
    record.update(overrides)
    return record


_DEFAULT = object()


def _check(records=_DEFAULT, expected=_DEFAULT, keys=None):
    records = {'tasks': _record()} if records is _DEFAULT else records
    return check_ledger_definition_provenance(
        records,
        expected_provenance=deepcopy(_EXPECTED) if expected is _DEFAULT
        else expected,
        content_hash_keys={n: 'sha256' for n in records}
        if keys is None and isinstance(records, dict) else keys)


def test_task_and_dataset_records_with_separate_hash_fields():
    records = {'dataset': _record(content_sha256='12' * 32),
               'tasks': _record()}
    del records['dataset']['sha256']
    expected = deepcopy(_EXPECTED)
    report = _check(records, expected=expected,
                    keys={'tasks': 'sha256', 'dataset': 'content_sha256'})
    assert report['schema_version'] == 1
    assert list(report['records']) == ['dataset', 'tasks']
    assert report['records']['dataset'] == {
        'content_hash_key': 'content_sha256', 'content_sha256': '12' * 32}
    assert report['object_definition'] == _DEFINITION
    assert json.loads(json.dumps(report, allow_nan=False)) == report
    # 返す写しを変えても入力へ波及しない。
    report['object_definition']['type_id'] = 'changed'
    assert expected['object_definition']['type_id'] == 'synthetic_type'


def test_hex_case_is_ignored_but_other_fields_are_exact():
    record = _record(object_definition_repo_commit='CD' * 20,
                     sha256='EF' * 32)
    record['object_definition']['normalized_text_sha256'] = 'AB' * 32
    assert _check({'tasks': record})['records']['tasks'][
        'content_sha256'] == 'ef' * 32
    # 定義版の 2 と '2' のような型違いは一致としない。
    record = _record()
    record['object_definition']['definition_version'] = 2
    expected = deepcopy(_EXPECTED)
    expected['object_definition']['definition_version'] = '2'
    with pytest.raises(ValueError, match='definition_version'):
        _check({'tasks': record}, expected=expected)


@pytest.mark.parametrize('key', sorted(_DEFINITION))
def test_missing_or_extra_definition_field_is_rejected(key):
    for mutate in ('missing', 'extra'):
        record = _record()
        if mutate == 'missing':
            del record['object_definition'][key]
        else:
            record['object_definition']['unknown'] = 1
        with pytest.raises(ValueError):
            _check({'tasks': record})


@pytest.mark.parametrize('key', ['object_definition',
                                 'object_definition_repo_commit'])
def test_legacy_record_without_provenance_is_rejected(key):
    record = _record()
    del record[key]
    with pytest.raises(ValueError, match='定義来歴が欠けています'):
        _check({'tasks': record})


@pytest.mark.parametrize('key,value', [
    ('type_id', ''), ('type_id', '  '), ('type_id', 1),
    ('schema_version', True), ('schema_version', 1.0),
    ('schema_version', '3'), ('definition_version', ''),
    ('definition_version', 1.5), ('definition_version', None),
    ('normalized_text_sha256', 'ab' * 31),
    ('normalized_text_sha256', 'zz' * 32),
    ('normalized_text_sha256', None),
    ('repository', ''), ('index_path', None),
])
def test_invalid_definition_values_are_rejected(key, value):
    record = _record()
    record['object_definition'][key] = value
    with pytest.raises(ValueError):
        _check({'tasks': record})


@pytest.mark.parametrize('key', sorted(_DEFINITION))
def test_definition_mismatch_is_rejected(key):
    record = _record()
    record['object_definition'][key] = {
        'schema_version': 4, 'normalized_text_sha256': '00' * 32,
    }.get(key, 'other')
    with pytest.raises(ValueError, match='一致しません'):
        _check({'tasks': record})


@pytest.mark.parametrize('commit', ['', 'cd' * 19, 'cd' * 33, 'zz' * 20,
                                    '00' * 20, None, 1])
def test_invalid_or_mismatched_commit_is_rejected(commit):
    with pytest.raises(ValueError):
        _check({'tasks': _record(object_definition_repo_commit=commit)})


def test_expected_provenance_is_validated_too():
    for expected in (None, {}, {**deepcopy(_EXPECTED), 'extra': 1},
                     _record()):
        with pytest.raises(ValueError):
            _check(expected=expected)


@pytest.mark.parametrize('records,keys', [
    ({}, {}), (None, {}), ({'': _record()}, {'': 'sha256'}),
    ({'tasks': []}, {'tasks': 'sha256'}),
    ({'tasks': _record()}, {}),
    ({'tasks': _record()}, {'tasks': 'sha256', 'extra': 'sha256'}),
    ({'tasks': _record()}, {'tasks': 'object_definition'}),
    ({'tasks': _record()}, {'tasks': 'object_definition_repo_commit'}),
    ({'tasks': _record()}, {'tasks': 'normalized_text_sha256'}),
    ({'tasks': _record()}, {'tasks': ''}),
    ({'tasks': _record()}, {'tasks': 'absent'}),
    ({'tasks': _record(sha256='ef' * 31)}, {'tasks': 'sha256'}),
    ({'tasks': _record(sha256=None)}, {'tasks': 'sha256'}),
])
def test_record_and_content_hash_configuration(records, keys):
    with pytest.raises(ValueError):
        _check(records, keys=keys)


def test_one_bad_record_rejects_the_whole_check():
    records = {'tasks': _record(), 'dataset': _record(sha256='12' * 32)}
    del records['dataset']['object_definition']
    with pytest.raises(ValueError, match='dataset'):
        _check(records)


def test_review_boundaries():
    # 16 進は返り値で小文字へそろい、64 桁コミットと整数の定義版も通る。
    expected = deepcopy(_EXPECTED)
    expected['object_definition'].update(
        definition_version=2, normalized_text_sha256='AB' * 32)
    expected['object_definition_repo_commit'] = 'CD' * 32
    record = _record(**deepcopy(expected))
    report = _check({'tasks': record}, expected=expected)
    assert report['object_definition_repo_commit'] == 'cd' * 32
    assert report['object_definition']['normalized_text_sha256'] == 'ab' * 32
    bad = []
    for key, value in [('type_id', ' synthetic_type'),
                       ('type_id', 'synthetic_type\n'),
                       ('type_id', 'SYNTHETIC_TYPE'),
                       ('definition_version', True),
                       ('normalized_text_sha256', 'a' * 63),
                       ('normalized_text_sha256', 'a' * 65),
                       ('normalized_text_sha256', 'ab' * 32 + '\n')]:
        record = _record()
        record['object_definition'][key] = value
        bad.append({'tasks': record})
    bad += [{'tasks': _record(object_definition_repo_commit=v)}
            for v in ('c' * 39, 'c' * 65, 'cd' * 20 + '\n')]
    bad += [{'tasks': _record(sha256=v)}
            for v in ('e' * 63, 'e' * 65, 'zz' * 32)]
    bad += [{'tasks': _record(object_definition=None)}, {1: _record()},
            {'  ': _record()}]
    for records in bad:
        with pytest.raises(ValueError):
            _check(records, keys={n: 'sha256' for n in records})
    # 期待側と記録側が同じ不正値でも通さない。
    record = _record()
    record['object_definition']['normalized_text_sha256'] = 'bad'
    expected = {k: deepcopy(record[k]) for k in
                ('object_definition', 'object_definition_repo_commit')}
    with pytest.raises(ValueError):
        _check({'tasks': record}, expected=expected)
    for keys in ('sha256', ['sha256'], {'tasks': 1}, {'tasks': '  '}):
        with pytest.raises(ValueError):
            check_ledger_definition_provenance(
                {'tasks': _record()}, expected_provenance=deepcopy(_EXPECTED),
                content_hash_keys=keys)
