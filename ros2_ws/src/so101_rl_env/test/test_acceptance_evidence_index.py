"""受入証拠索引の合成テスト。"""

import copy
import hashlib
import inspect

import pytest

from so101_rl_env.acceptance_evidence_index import (
    build_acceptance_evidence_index,
)
from so101_rl_env.run_manifest import canonical_json_bytes

LEDGER = 'a' * 64


def _sha(report):
    return hashlib.sha256(canonical_json_bytes(report)).hexdigest()


def _expected(item='item-a', artifact='artifact-1'):
    return {'item_id': item, 'artifact_id': artifact}


def _entry(item='item-a', artifact='artifact-1', report=None, tasks=(),
           source='source-1', profile='profile-1'):
    report = {'value': 1} if report is None else report
    return {
        'item_id': item,
        'artifact_id': artifact,
        'report': report,
        'declared_sha256': _sha(report),
        'provenance': {'source_ref': source, 'profile_ref': profile},
        'task_ids': list(tasks),
    }


def _build(entries=(), expected=(), keys=('source_ref', 'profile_ref'),
           ledger=LEDGER, discarded=()):
    return build_acceptance_evidence_index(
        entries,
        expected_artifacts=expected,
        provenance_keys=keys,
        discarded_ledger_sha256=ledger,
        discarded_task_ids=discarded,
    )


def _pairs(rows):
    return [(r['item_id'], r['artifact_id']) for r in rows]


def test_order_missing_and_orphan():
    expected = [
        _expected('item-b', 'artifact-1'),
        _expected('item-a', 'artifact-2'),
        _expected('item-c', 'artifact-1'),
        _expected('item-a', 'artifact-1'),
        _expected('item-d', 'artifact-1'),
    ]
    entries = [
        _entry('item-z', 'artifact-1'),
        _entry('item-a', 'artifact-1'),
        _entry('item-a', 'artifact-2'),
        _entry('item-y', 'artifact-1'),
        _entry('item-b', 'artifact-1'),
    ]
    result = _build(entries, expected)

    assert result['expected_artifact_count'] == 5
    assert result['present_artifact_count'] == 5
    assert _pairs(result['missing_artifacts']) == [
        ('item-c', 'artifact-1'), ('item-d', 'artifact-1'),
    ]
    assert _pairs(result['orphan_artifacts']) == [
        ('item-z', 'artifact-1'), ('item-y', 'artifact-1'),
    ]
    assert _pairs(result['artifacts']) == [
        ('item-b', 'artifact-1'),
        ('item-a', 'artifact-2'),
        ('item-a', 'artifact-1'),
        ('item-z', 'artifact-1'),
        ('item-y', 'artifact-1'),
    ]


def test_report_key_order_does_not_change_digest():
    first = {'b': {'d': 1, 'c': 2}, 'a': [1.5, None, True, '値']}
    second = {'a': [1.5, None, True, '値'], 'b': {'c': 2, 'd': 1}}
    entry = _entry(report=second)
    entry['declared_sha256'] = _sha(first)

    artifact = _build([entry])['artifacts'][0]

    assert artifact['report_sha256'] == _sha(first)
    assert artifact['report_keys'] == ['a', 'b']


def test_changed_value_is_rejected():
    entry = _entry(report={'value': 1})
    entry['report']['value'] = 2

    with pytest.raises(ValueError):
        _build([entry])


@pytest.mark.parametrize('report, version', [
    ({'schema_version': 3}, 3),
    ({'schema_version': -1}, -1),
    ({'schema_version': 0}, 0),
    ({'value': 1}, None),
    ({}, None),
    ({'nested': {'schema_version': 'x'}}, None),
])
def test_report_schema_version(report, version):
    artifact = _build([_entry(report=report)])['artifacts'][0]

    assert artifact['report_schema_version'] == version


def test_discarded_task_correspondence():
    entries = [
        _entry('item-a', tasks=['task-3', 'task-x', 'task-1']),
        _entry('item-b', tasks=['task-1', 'task-x', 'task-b']),
        _entry('item-c', tasks=[]),
    ]
    result = _build(
        entries, discarded=['task-1', 'task-2', 'task-3', 'task-4'])

    assert result['discarded_ledger_sha256'] == LEDGER
    assert result['discarded_task_count'] == 4
    assert result['referenced_discarded_task_ids'] == ['task-1', 'task-3']
    assert result['unreferenced_discarded_task_ids'] == ['task-2', 'task-4']
    assert result['unledgered_task_ids'] == ['task-b', 'task-x']
    assert [a['task_ids'] for a in result['artifacts']] == [
        ['task-3', 'task-x', 'task-1'], ['task-1', 'task-x', 'task-b'], [],
    ]
    assert [a['unledgered_task_ids'] for a in result['artifacts']] == [
        ['task-x'], ['task-x', 'task-b'], [],
    ]


def test_provenance_values_are_sorted_unique_in_key_order():
    entries = [
        _entry('item-a', source='source-2', profile='profile-1'),
        _entry('item-b', source='source-1', profile='profile-1'),
        _entry('item-c', source='source-2', profile='profile-1'),
    ]
    result = _build(entries, keys=['profile_ref', 'source_ref'])

    assert list(result['provenance_values'].items()) == [
        ('profile_ref', ['profile-1']),
        ('source_ref', ['source-1', 'source-2']),
    ]
    assert list(result['artifacts'][0]['provenance']) == [
        'profile_ref', 'source_ref',
    ]


def test_empty_provenance_keys():
    entry = _entry()
    entry['provenance'] = {}

    result = _build([entry], keys=[])

    assert result['provenance_values'] == {}
    assert result['artifacts'][0]['provenance'] == {}


def test_all_empty():
    assert _build(keys=[]) == {
        'schema_version': 1,
        'expected_artifact_count': 0,
        'present_artifact_count': 0,
        'missing_artifacts': [],
        'orphan_artifacts': [],
        'artifacts': [],
        'discarded_ledger_sha256': LEDGER,
        'discarded_task_count': 0,
        'referenced_discarded_task_ids': [],
        'unreferenced_discarded_task_ids': [],
        'unledgered_task_ids': [],
        'provenance_values': {},
    }
    assert _build()['provenance_values'] == {
        'source_ref': [], 'profile_ref': [],
    }


@pytest.mark.parametrize('kwargs', [
    {'expected': [_expected(), _expected()]},
    {'entries': [_entry(), _entry(report={'value': 2})]},
    {'keys': ['source_ref', 'source_ref']},
    {'entries': [_entry(tasks=['task-1', 'task-1'])]},
    {'discarded': ['task-1', 'task-1']},
])
def test_duplicates_are_rejected(kwargs):
    with pytest.raises(ValueError):
        _build(**kwargs)


@pytest.mark.parametrize('field', list(_entry()))
def test_entry_missing_field_is_rejected(field):
    entry = _entry()
    del entry[field]

    with pytest.raises(ValueError):
        _build([entry])


@pytest.mark.parametrize('kwargs', [
    {'entries': [{**_entry(), 'extra': 1}]},
    {'expected': [{**_expected(), 'extra': 1}]},
    {'expected': [{'item_id': 'item-a'}]},
    {'expected': [{'artifact_id': 'artifact-1'}]},
])
def test_wrong_row_keys_are_rejected(kwargs):
    with pytest.raises(ValueError):
        _build(**kwargs)


@pytest.mark.parametrize('provenance', [
    {},
    {'source_ref': 'source-1'},
    {'source_ref': 'source-1', 'other_ref': 'other-1'},
    {'source_ref': 'source-1', 'profile_ref': 'profile-1', 'x': 'x-1'},
    None,
    [('source_ref', 'source-1'), ('profile_ref', 'profile-1')],
])
def test_provenance_mismatch_is_rejected(provenance):
    entry = _entry()
    entry['provenance'] = provenance

    with pytest.raises(ValueError):
        _build([entry])


@pytest.mark.parametrize('bad', ['', ' \t\n', '　', None, 1])
@pytest.mark.parametrize('make_kwargs', [
    lambda bad: {'expected': [_expected(item=bad)]},
    lambda bad: {'expected': [_expected(artifact=bad)]},
    lambda bad: {'entries': [_entry(item=bad)]},
    lambda bad: {'entries': [_entry(artifact=bad)]},
    lambda bad: {'entries': [_entry(tasks=[bad])]},
    lambda bad: {'entries': [_entry(source=bad)]},
    lambda bad: {'keys': [bad]},
    lambda bad: {'discarded': [bad]},
], ids=[
    'expected-item', 'expected-artifact', 'entry-item', 'entry-artifact',
    'task', 'provenance-value', 'provenance-key', 'discarded',
])
def test_blank_or_non_string_text_is_rejected(make_kwargs, bad):
    with pytest.raises(ValueError):
        _build(**make_kwargs(bad))


@pytest.mark.parametrize('bad', [
    'A' * 64, 'a' * 63, 'a' * 65, 'g' * 64, 'a' * 64 + '\n', '', None, 1,
    b'a' * 64,
])
def test_invalid_sha256_is_rejected(bad):
    with pytest.raises(ValueError):
        _build(ledger=bad)
    entry = _entry()
    entry['declared_sha256'] = bad
    with pytest.raises(ValueError):
        _build([entry])


def test_uppercase_declared_sha256_is_rejected():
    entry = _entry()
    entry['declared_sha256'] = entry['declared_sha256'].upper()

    with pytest.raises(ValueError):
        _build([entry])


def _cyclic_dict():
    value = {}
    value['self'] = value
    return value


def _cyclic_list():
    value = []
    value.append(value)
    return {'list': value}


def _too_deep():
    value = []
    for _ in range(100_000):
        value = [value]
    return {'deep': value}


@pytest.mark.parametrize('report', [
    None,
    [],
    'text',
    {'a': float('nan')},
    {'a': [{'b': float('inf')}]},
    {'a': {'b': [float('-inf')]}},
    {1: 'a'},
    {'a': [{2: 'b'}]},
    {'a': (1, 2)},
    {'a': {1, 2}},
    {'a': b'bytes'},
    {'a': object()},
    _cyclic_dict(),
    _cyclic_list(),
    _too_deep(),
    {'schema_version': True},
    {'schema_version': '1'},
    {'schema_version': 1.0},
    {'schema_version': None},
], ids=[
    'none', 'list', 'str', 'nan', 'nested-inf', 'nested-neg-inf', 'int-key',
    'nested-int-key', 'tuple', 'set', 'bytes', 'object', 'cyclic-dict',
    'cyclic-list', 'too-deep', 'version-bool', 'version-str', 'version-float',
    'version-none',
])
def test_invalid_report_is_rejected(report):
    entry = _entry()
    entry['report'] = report

    # 指紋の不一致ではなく report 自体の理由で拒否されることを確かめる。
    with pytest.raises(ValueError, match='report'):
        _build([entry])


def test_shared_reference_is_not_a_cycle():
    shared = [1]

    _build([_entry(report={'a': shared, 'b': shared})])


@pytest.mark.parametrize('bad', ['text', {}, {'a'}, None, iter([])])
@pytest.mark.parametrize('name', [
    'entries', 'expected', 'keys', 'discarded', 'tasks',
])
def test_non_list_sequences_are_rejected(name, bad):
    if name == 'tasks':
        entry = _entry()
        entry['task_ids'] = bad
        kwargs = {'entries': [entry]}
    else:
        kwargs = {name: bad}

    with pytest.raises(ValueError):
        _build(**kwargs)


@pytest.mark.parametrize('name', ['entries', 'expected'])
@pytest.mark.parametrize('row', [None, 'row', ['item-a', 'artifact-1']])
def test_non_dict_rows_are_rejected(name, row):
    with pytest.raises(ValueError):
        _build(**{name: [row]})


def test_tuples_are_accepted():
    entry = _entry()
    entry['task_ids'] = ('task-1',)

    result = _build(
        (entry,), (_expected(),), keys=('source_ref', 'profile_ref'),
        discarded=('task-1',))

    assert result['artifacts'][0]['task_ids'] == ['task-1']


def test_inputs_are_not_mutated_or_shared_with_output():
    inputs = {
        'entries': [
            _entry('item-z', report={'nested': {'list': [1]}},
                   tasks=['task-2', 'task-x']),
            _entry('item-a', tasks=['task-1']),
        ],
        'expected': [_expected(), _expected('item-b')],
        'keys': ['source_ref', 'profile_ref'],
        'discarded': ['task-2', 'task-1'],
    }
    original = copy.deepcopy(inputs)

    result = _build(**inputs)
    assert inputs == original

    for artifact in result['artifacts']:
        artifact['task_ids'].append('changed')
        artifact['unledgered_task_ids'].append('changed')
        artifact['report_keys'].append('changed')
        artifact['provenance']['source_ref'] = 'changed'
    for value in result.values():
        if isinstance(value, list):
            value.clear()
    result['provenance_values']['source_ref'].append('changed')
    assert inputs == original


def test_output_has_only_observation_fields():
    result = _build(
        [_entry('item-a'), _entry('item-z')],
        [_expected('item-a'), _expected('item-b')],
    )

    assert set(result) == {
        'schema_version', 'expected_artifact_count',
        'present_artifact_count', 'missing_artifacts', 'orphan_artifacts',
        'artifacts', 'discarded_ledger_sha256', 'discarded_task_count',
        'referenced_discarded_task_ids', 'unreferenced_discarded_task_ids',
        'unledgered_task_ids', 'provenance_values',
    }
    for artifact in result['artifacts']:
        assert set(artifact) == {
            'item_id', 'artifact_id', 'report_sha256',
            'report_schema_version', 'report_keys', 'provenance', 'task_ids',
            'unledgered_task_ids',
        }
    for row in result['missing_artifacts'] + result['orphan_artifacts']:
        assert set(row) == {'item_id', 'artifact_id'}


def test_signature_has_no_defaults():
    parameters = inspect.signature(build_acceptance_evidence_index).parameters

    assert list(parameters) == [
        'entries', 'expected_artifacts', 'provenance_keys',
        'discarded_ledger_sha256', 'discarded_task_ids',
    ]
    assert all(p.default is p.empty for p in parameters.values())
    assert [p.kind for p in parameters.values()] == (
        [inspect.Parameter.POSITIONAL_OR_KEYWORD]
        + [inspect.Parameter.KEYWORD_ONLY] * 4
    )
