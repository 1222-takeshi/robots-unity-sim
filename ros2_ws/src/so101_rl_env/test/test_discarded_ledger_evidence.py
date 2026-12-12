"""破棄台帳の実体から受入証拠索引を作る処理の合成テスト。"""

import copy
import hashlib
import inspect
import json
from pathlib import Path

import pytest

from so101_rl_env import discarded_tasks as dt
from so101_rl_env.acceptance_evidence_index import (
    build_acceptance_evidence_index,
)
from so101_rl_env.discarded_ledger_evidence import (
    build_evidence_index_from_discarded_ledger as build_from_ledger,
)
from so101_rl_env.run_manifest import canonical_json_bytes

A, B = [0.2, 0.01, 0.02], [0.2, 0.02, 0.02]
KEYS = ['source_ref']
EXPECTED = [{'item_id': 'item-a', 'artifact_id': 'artifact-1'},
            {'item_id': 'item-b', 'artifact_id': 'artifact-1'}]


def _task(task_id, block_pos=A):
    return {'task_id': task_id, 'block_pos': block_pos,
            'origin': 'synthetic', 'purpose': 'TA6'}


def _entry(tasks):
    report = {'value': 1}
    return {
        **EXPECTED[0],
        'report': report,
        'declared_sha256': _sha(canonical_json_bytes(report)),
        'provenance': {'source_ref': 'source-1'},
        'task_ids': list(tasks),
    }


def _sha(content):
    return hashlib.sha256(content).hexdigest()


def _build(path, entries=(), sha256=None):
    return build_from_ledger(
        entries, expected_artifacts=EXPECTED, provenance_keys=KEYS,
        discarded_ledger_path=path,
        expected_discarded_ledger_sha256=(
            _sha(path.read_bytes()) if sha256 is None else sha256))


@pytest.fixture
def ledger(tmp_path):
    path = tmp_path / 'ledger.json'
    # ID の辞書順と台帳順を変えて、台帳順が保たれることを確かめる。
    dt.record_tasks(path, [_task('c'), _task('a', B),
                           _task('b', [0.3, 0.0, 0.02])])
    dt.record_result(path, 'a', 'failed')
    return path


def test_ledger_observation_and_index(ledger):
    entries = [_entry(['a', 'unknown'])]
    sha256 = _sha(ledger.read_bytes())

    result = _build(ledger, entries)

    observed = result['discarded_ledger']
    assert observed == {
        'sha256': sha256,
        'task_count': 3,
        'tasks': [
            {**_task('c'), 'status': 'recorded'},
            {**_task('a', B), 'status': 'failed'},
            {**_task('b', [0.3, 0.0, 0.02]), 'status': 'recorded'},
        ],
        'status_counts': {
            'recorded': 2, 'succeeded': 0, 'failed': 1, 'aborted': 0},
        'duplicate_positions': [],
    }
    assert list(observed['status_counts']) == [
        'recorded', 'succeeded', 'failed', 'aborted']
    index = result['evidence_index']
    assert index == build_acceptance_evidence_index(
        entries, expected_artifacts=EXPECTED, provenance_keys=KEYS,
        discarded_ledger_sha256=sha256, discarded_task_ids=['c', 'a', 'b'])
    # 台帳未掲載と未参照は例外にせず、索引の観測に残る。
    assert index['unledgered_task_ids'] == ['unknown']
    assert index['unreferenced_discarded_task_ids'] == ['c', 'b']


def test_output_has_only_observation_fields(ledger):
    result = _build(ledger)

    assert set(result) == {
        'schema_version', 'discarded_ledger', 'evidence_index'}
    assert result['schema_version'] == 1
    assert set(result['discarded_ledger']) == {
        'sha256', 'task_count', 'tasks', 'status_counts',
        'duplicate_positions'}
    for task in result['discarded_ledger']['tasks']:
        assert set(task) == {
            'task_id', 'block_pos', 'origin', 'purpose', 'status'}


def test_changed_ledger_is_rejected_with_old_digest(ledger):
    old = _sha(ledger.read_bytes())
    dt.record_result(ledger, 'c', 'succeeded')

    with pytest.raises(ValueError, match='指紋が一致しません'):
        _build(ledger, sha256=old)
    with pytest.raises(ValueError, match='指紋が一致しません'):
        _build(ledger, sha256='0' * 64)


@pytest.mark.parametrize('bad', [
    'A' * 64, 'a' * 63, 'a' * 65, 'g' * 64, '', 1, b'a' * 64])
def test_invalid_expected_digest(ledger, bad):
    with pytest.raises(ValueError, match='64 桁'):
        _build(ledger, sha256=bad)


@pytest.mark.parametrize('make_path', [
    lambda tmp: tmp / 'missing.json', lambda tmp: tmp,
    lambda tmp: None, lambda tmp: 1, lambda tmp: 'bad\0path',
], ids=['missing', 'directory', 'none', 'int', 'nul'])
def test_unreadable_path(tmp_path, make_path):
    with pytest.raises(ValueError, match='読み取れません'):
        _build(make_path(tmp_path), sha256='a' * 64)


ROW = {**_task('a'), 'status': 'recorded'}


@pytest.mark.parametrize('version, rows, message', [
    (1, [ROW, ROW], '重複'), (2, [], '版')])
def test_broken_ledger_with_matching_digest(tmp_path, version, rows,
                                            message):
    path = tmp_path / 'ledger.json'
    path.write_text(json.dumps({'schema_version': version, 'tasks': rows}))

    with pytest.raises(ValueError, match=message):
        _build(path)


def test_deeply_nested_ledger_with_matching_digest(tmp_path):
    path = tmp_path / 'ledger.json'
    path.write_bytes(b'[' * 100000)

    with pytest.raises(ValueError, match='破棄台帳が不正です'):
        _build(path)


def test_status_counts_for_every_status(tmp_path):
    path = tmp_path / 'ledger.json'
    counts = {'recorded': 1, 'succeeded': 2, 'failed': 3, 'aborted': 4}
    for status, count in counts.items():
        for i in range(count):
            task_id = f'{status}-{i}'
            dt.record_tasks(path, [_task(task_id)])
            if status != 'recorded':
                dt.record_result(path, task_id, status)

    assert _build(path)['discarded_ledger']['status_counts'] == counts


def test_empty_ledger(tmp_path):
    path = tmp_path / 'ledger.json'
    path.write_text('{"schema_version": 1, "tasks": []}')

    result = _build(path)

    assert result['discarded_ledger'] == {
        'sha256': _sha(path.read_bytes()),
        'task_count': 0,
        'tasks': [],
        'status_counts': {
            'recorded': 0, 'succeeded': 0, 'failed': 0, 'aborted': 0},
        'duplicate_positions': [],
    }
    assert result['evidence_index']['discarded_task_count'] == 0


def test_duplicate_positions_in_first_seen_order(tmp_path):
    path = tmp_path / 'ledger.json'
    dt.record_tasks(path, [
        _task('z', B),
        # -0.0 側を先に置き、正規化がなければキーに符号が残るようにする。
        _task('x', [-0.0, -1e-12, 0.02]),
        _task('single', [0.3, 0.0, 0.02]),
        _task('y', [0.0, 0.0, 0.02]),
        _task('w', A),
        _task('v', [0.200000000001, 0.01, 0.02]),
        _task('u', B),
        _task('t', B),
        _task('apart', [0.200000002, 0.01, 0.02]),
    ])

    duplicates = _build(path)['discarded_ledger']['duplicate_positions']

    assert duplicates == [
        {'position_key': B, 'task_ids': ['z', 'u', 't']},
        {'position_key': [0.0, 0.0, 0.02], 'task_ids': ['x', 'y']},
        {'position_key': A, 'task_ids': ['w', 'v']},
    ]
    # 0.0 == -0.0 なので、符号は文字列表現で確かめる。
    assert str(duplicates[1]['position_key']) == '[0.0, 0.0, 0.02]'


def test_ledger_is_read_once(ledger, monkeypatch):
    sha256 = _sha(ledger.read_bytes())
    read_bytes = Path.read_bytes
    reads = []

    def counting(path):
        reads.append(path)
        content = read_bytes(path)
        # 読んだ直後に消し、どの手段で読み直しても失敗するようにする。
        path.unlink()
        return content

    monkeypatch.setattr(Path, 'read_bytes', counting)
    _build(ledger, sha256=sha256)

    assert reads == [ledger]


def test_inputs_are_not_mutated(ledger):
    inputs = ([_entry(['a'])], copy.deepcopy(EXPECTED), list(KEYS))
    original = copy.deepcopy(inputs)
    content = ledger.read_bytes()
    entries, expected, keys = inputs
    kwargs = {
        'expected_artifacts': expected, 'provenance_keys': keys,
        'discarded_ledger_path': ledger,
        'expected_discarded_ledger_sha256': _sha(content)}

    result = build_from_ledger(entries, **kwargs)
    pristine = copy.deepcopy(result)
    result['discarded_ledger']['tasks'][0]['block_pos'].clear()
    result['evidence_index']['artifacts'][0]['task_ids'].clear()
    result['evidence_index']['missing_artifacts'][0].clear()

    assert inputs == original
    assert ledger.read_bytes() == content
    assert build_from_ledger(entries, **kwargs) == pristine


def test_signature():
    parameters = inspect.signature(build_from_ledger).parameters

    # 申告 ID と申告指紋は受け取らない。
    assert list(parameters) == [
        'entries', 'expected_artifacts', 'provenance_keys',
        'discarded_ledger_path', 'expected_discarded_ledger_sha256']
    assert all(p.default is p.empty for p in parameters.values())
    assert [p.kind for p in parameters.values()] == (
        [inspect.Parameter.POSITIONAL_OR_KEYWORD]
        + [inspect.Parameter.KEYWORD_ONLY] * 4)
