"""台帳ファイルと定義実体の照合を、合成台帳と合成複製で検証する。

複製は既存の定義解決部品と定義ファイルを一時領域へ写して新規に
コミットしたもので、実台帳・実複製・正式な固定コミットには触れない。
"""

from copy import deepcopy
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

import pytest

from so101_rl_env.ledger_definition_check import (
    check_ledger_definition_files)

# 写した既存定義そのものの参照で、正式登録の具体値ではない。
_DEFINITION = {
    'type_id': 'block_cube_40', 'schema_version': 1,
    'definition_version': 1,
    'normalized_text_sha256':
        '576b66a6df9caa1fdbb7ce7cda04ece97cab59c9069383ff0e30a46863c9a7c4',
    'repository': 'synthetic/repo',
    'index_path': 'object_definitions/index.yaml'}


def _repo_root():
    root = Path(__file__).resolve().parents[4]
    if (root / 'object_definitions' / 'index.yaml').is_file():
        return root
    tools = root / 'tools'
    if tools.exists() and (
            tools.resolve().parent / 'object_definitions' / 'index.yaml'
            ).is_file():
        return tools.resolve().parent
    return root


@pytest.fixture(scope='module')
def repo(tmp_path_factory):
    """既存解決部品と定義だけを持つ合成複製と、そのコミットを返す。"""
    origin, root = _repo_root(), tmp_path_factory.mktemp('repo')
    shutil.copytree(origin / 'object_definitions',
                    root / 'object_definitions')
    tools = root / 'tools' / 'sim2real'
    tools.mkdir(parents=True)
    for name in ('object_definition_compat.py', 'object_definitions.py',
                 'normalize_object_definition.py'):
        shutil.copy2(origin / 'tools' / 'sim2real' / name, tools / name)
    for args in (['init', '-q'], ['config', 'user.email', 't@example.com'],
                 ['config', 'user.name', 'Test'], ['add', '.'],
                 ['commit', '-qm', 'synthetic']):
        subprocess.run(['git', *args], cwd=root, check=True,
                       capture_output=True)
    commit = subprocess.check_output(
        ['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
    return root, commit


def _expected(repo, **overrides):
    expected = {'object_definition': deepcopy(_DEFINITION),
                'object_definition_repo_commit': repo[1]}
    expected['object_definition'].update(overrides)
    return expected


def _source(path, collection='task_sets', record='set_a',
            content_key='sha256', **overrides):
    source = {'path': path,
              'expected_sha256': hashlib.sha256(
                  Path(path).read_bytes()).hexdigest(),
              'schema_version': 1, 'collection_key': collection,
              'record_id': record, 'content_hash_key': content_key}
    source.update(overrides)
    return source


def _ledger(tmp_path, repo, name='tasks.json', collection='task_sets',
            record_id='set_a', record=None, expected=None, **top):
    if record is None:
        record = {**deepcopy(expected or _expected(repo)),
                  'sha256': 'ef' * 32, 'count': 2}
    data = {'schema_version': 1, collection: {record_id: record}, **top}
    path = tmp_path / name
    path.write_text(json.dumps(data), encoding='utf-8')
    return path


def _check(repo, sources, expected=None, root=None):
    return check_ledger_definition_files(
        sources, expected_provenance=expected or _expected(repo),
        definition_repo_root=repo[0] if root is None else root)


def test_two_ledgers_resolved_against_synthetic_repo(tmp_path, repo):
    # 明示していない旧記録が同居しても、選択した記録だけを検査する。
    tasks = _ledger(tmp_path, repo)
    data = json.loads(tasks.read_text())
    data['task_sets']['legacy'] = {'sha256': '12' * 32}
    tasks.write_text(json.dumps(data), encoding='utf-8')
    record = {**_expected(repo), 'content_sha256': '34' * 32}
    datasets = _ledger(tmp_path, repo, 'datasets.json', 'datasets',
                       'data_a', record=record)
    before = (tasks.read_bytes(), datasets.read_bytes())
    report = _check(repo, {
        'tasks': _source(tasks),
        'dataset': _source(datasets, 'datasets', 'data_a',
                           'content_sha256')})
    assert report['schema_version'] == 1
    assert report['object_definition'] == _DEFINITION
    assert report['object_definition_repo_commit'] == repo[1]
    assert list(report['records']) == ['dataset', 'tasks']
    assert report['records']['tasks']['ledger_sha256'] == hashlib.sha256(
        before[0]).hexdigest()
    assert report['records']['dataset']['content_sha256'] == '34' * 32
    assert (tasks.read_bytes(), datasets.read_bytes()) == before
    assert json.loads(json.dumps(report, allow_nan=False)) == report


@pytest.mark.parametrize('mutate', [
    lambda s: s.update(expected_sha256='00' * 32),
    lambda s: s.update(schema_version=2),
    lambda s: s.update(schema_version=True),
    lambda s: s.update(collection_key='datasets'),
    lambda s: s.update(record_id='missing'),
    lambda s: s.update(content_hash_key=' object_definition'),
    lambda s: s.update(extra=1),
    lambda s: s.pop('record_id'),
    lambda s: s.update(expected_sha256='ef' * 31),
    lambda s: s.update(path=''),
])
def test_source_specification_and_ledger_mismatch_rejected(
        tmp_path, repo, mutate):
    source = _source(_ledger(tmp_path, repo))
    mutate(source)
    with pytest.raises(ValueError):
        _check(repo, {'tasks': source})


@pytest.mark.parametrize('violation', [
    # 正常台帳へ違反を 1 つだけ足す。厳密でない解析なら通ってしまう。
    lambda raw: raw.replace('"schema_version": 1',
                            '"schema_version": 1, "schema_version": 1', 1),
    lambda raw: raw.replace('"count": 2', '"count": 2, "count": 2'),
    lambda raw: raw.replace('"count": 2', '"count": NaN'),
    lambda raw: raw.replace('"count": 2', '"count": 1e999'),
])
def test_strict_ledger_json_rejected(tmp_path, repo, violation):
    path = _ledger(tmp_path, repo)
    path.write_text(violation(path.read_text()), encoding='utf-8')
    with pytest.raises(ValueError, match='台帳 JSON が不正'):
        _check(repo, {'tasks': _source(path)})


@pytest.mark.parametrize('raw', [
    '{"schema_version": 1, "task_sets": {"set_a": []}}',
    '{"schema_version": 1, "task_sets": []}',
    '[]',
    'not json',
])
def test_ledger_shape_rejected(tmp_path, repo, raw):
    path = tmp_path / 'tasks.json'
    path.write_text(raw, encoding='utf-8')
    with pytest.raises(ValueError):
        _check(repo, {'tasks': _source(path)})


def test_empty_duplicate_missing_and_provenance_failures(tmp_path, repo):
    path = _ledger(tmp_path, repo)
    for sources in ({}, [], {'a': _source(path), 'b': _source(path)},
                    {'a': {**_source(path),
                           'path': tmp_path / 'missing.json'}},
                    {'a': {**_source(path),
                           'path': '~no_such_user_zzz/ledger.json'}}):
        with pytest.raises(ValueError):
            _check(repo, sources)
    # 来歴欠落と期待との不一致は既存検証で拒否される。
    for record in ({'sha256': 'ef' * 32},
                   {**_expected(repo, definition_version=2),
                    'sha256': 'ef' * 32}):
        bad = _ledger(tmp_path, repo, 'bad.json', record=record)
        with pytest.raises(ValueError):
            _check(repo, {'tasks': _source(bad)})


@pytest.mark.parametrize('overrides', [
    {'normalized_text_sha256': 'ab' * 32},
    {'type_id': 'unknown_type'},
    {'definition_version': 2},
    {'index_path': 'elsewhere/index.yaml'},
])
def test_definition_entity_mismatch_rejected(tmp_path, repo, overrides):
    # 台帳と期待が互いに一致していても、実体と合わなければ通さない。
    expected = _expected(repo, **overrides)
    path = _ledger(tmp_path, repo, expected=expected)
    with pytest.raises(ValueError):
        _check(repo, {'tasks': _source(path)}, expected=expected)


def test_commit_dirty_and_incomplete_repo_rejected(tmp_path, repo):
    expected = _expected(repo)
    expected['object_definition_repo_commit'] = 'cd' * 20
    path = _ledger(tmp_path, repo, expected=expected)
    with pytest.raises(ValueError, match='コミット'):
        _check(repo, {'tasks': _source(path)}, expected=expected)
    path = _ledger(tmp_path, repo, 'clean.json')
    stray = repo[0] / 'object_definitions' / 'stray.yaml'
    stray.write_text('# stray\n', encoding='utf-8')
    try:
        with pytest.raises(ValueError, match='未コミット差分'):
            _check(repo, {'tasks': _source(path)})
    finally:
        stray.unlink()
    for root in (tmp_path / 'missing', tmp_path, ''):
        with pytest.raises(ValueError):
            _check(repo, {'tasks': _source(path)}, root=root)
