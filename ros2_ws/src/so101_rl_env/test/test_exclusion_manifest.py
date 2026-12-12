"""exclusion_manifest の集約・監査記録・拒否条件のテスト。"""

import hashlib
import json

import pytest

from so101_rl_env.collect_vla2 import CandidatePool, position_key
from so101_rl_env.exclusion_manifest import (build_exclusion_manifest,
                                             excluded_position_keys)

pytestmark = pytest.mark.filterwarnings('error::RuntimeWarning')
A, B, C = ([0.2, y, 0.02] for y in (0.01, 0.02, 0.03))


def _source(tmp_path, source_id, key, rows):
    content = json.dumps({key: rows}).encode()
    path = tmp_path / f'{source_id}.json'
    path.write_bytes(content)
    return {'source_id': source_id, 'path': str(path), 'expected_key': key,
            'expected_sha256': hashlib.sha256(content).hexdigest(),
            'expected_rows': len(rows)}


def _tasks(tmp_path, *positions, source_id='src'):
    return _source(tmp_path, source_id, 'tasks',
                   [{'block_pos': p} for p in positions])


def test_mixed_sources_keep_every_occurrence(tmp_path):
    tasks = _tasks(tmp_path, B, A, B, source_id='tasks')
    episodes = _source(tmp_path, 'episodes', 'episodes',
                       [{'block_pos': A, 'object_pos': C}])
    manifest = build_exclusion_manifest([tasks, episodes])

    assert json.loads(json.dumps(manifest)) == manifest
    assert manifest['schema_version'] == 1
    assert manifest['sources'] == [
        {'source_id': s['source_id'], 'path': s['path'],
         'key': s['expected_key'], 'sha256': s['expected_sha256'],
         'rows': rows, 'unique_positions': unique}
        for s, rows, unique in ((tasks, 3, 2), (episodes, 1, 1))]
    assert manifest['positions'] == [
        {'position': A, 'occurrences': [
            {'source_id': 'tasks', 'row': 1},
            {'source_id': 'episodes', 'row': 0}]},
        {'position': B, 'occurrences': [
            {'source_id': 'tasks', 'row': 0},
            {'source_id': 'tasks', 'row': 2}]}]
    # 終端位置の C ではなく初期位置を使う。
    assert excluded_position_keys(manifest) == {
        position_key(A), position_key(B)}


def test_discarded_tasks_are_removed_from_candidates(tmp_path):
    manifest = build_exclusion_manifest([_tasks(tmp_path, A, B)])
    # 9 桁より細かい差は同じ位置とみなす。
    drawn = [{'block_pos': p} for p in ([A[0] + 1e-12, *A[1:]], B, C)]
    pool = CandidatePool(lambda seed, count: (drawn, count), 0, 3,
                         excluded_position_keys(manifest))

    assert pool.next_position() == C
    assert pool.excluded_removed == 2


@pytest.mark.parametrize('override', [
    {'path': 'missing.json'}, {'expected_rows': 2}, {'expected_rows': True},
    {'expected_sha256': '0' * 64}, {'expected_sha256': 'short'},
    {'expected_key': 'episodes'}, {'expected_key': 'other'},
])
def test_rejects_unmet_expectations(tmp_path, override):
    source = _tasks(tmp_path, A)
    if override.get('expected_sha256') == 'short':
        override = {'expected_sha256': source['expected_sha256'][:12]}
    with pytest.raises(ValueError, match='出典 src'):
        build_exclusion_manifest([dict(source, **override)])


@pytest.mark.parametrize('content', [
    b'{', b'[]', b'{"tasks": {}}', b'{"tasks": [1]}', b'{"tasks": [{}]}',
    *(f'{{"tasks": [{{"block_pos": {value}}}]}}'.encode() for value in (
        '[0, 0]', '[0, 0, 0, 0]', '[0, 0, "0"]', '[0, 0, true]',
        '[0, 0, NaN]', '[0, 0, Infinity]', '[0, 0, 1e308]', 'null')),
])
def test_rejects_bad_content(tmp_path, content):
    source = _tasks(tmp_path, A)
    (tmp_path / 'src.json').write_bytes(content)
    source['expected_sha256'] = hashlib.sha256(content).hexdigest()
    with pytest.raises(ValueError, match='出典 src'):
        build_exclusion_manifest([source])


def test_rejects_empty_and_duplicate_sources(tmp_path):
    with pytest.raises(ValueError):
        build_exclusion_manifest([])
    source = _tasks(tmp_path, A)
    with pytest.raises(ValueError, match='src.*重複'):
        build_exclusion_manifest([source, source])


@pytest.mark.parametrize('manifest', [
    None, {'positions': []}, {'schema_version': 2, 'positions': []},
    {'schema_version': 1},
    {'schema_version': 1, 'positions': [{'position': [0, 0]}]},
])
def test_rejects_invalid_manifest(manifest):
    with pytest.raises(ValueError):
        excluded_position_keys(manifest)


@pytest.mark.parametrize('content, message', [
    # 後勝ちなら有効になる重複も、最上位・入れ子・\u 逃避形とも拒否する。
    (b'{"tasks": [], "tasks": [{"block_pos": [0.2, 0.01, 0.02]}]}',
     '重複'),
    (rb'{"tasks": [], "tas\u006bs": [{"block_pos": [0.2, 0.01, 0.02]}]}',
     '重複'),
    (b'{"tasks": [{"block_pos": [9, 9, 9],'
     b' "block_pos": [0.2, 0.01, 0.02]}]}', '重複'),
    *((('{"tasks": [{"block_pos": [0.2, 0.01, 0.02]}],'
        f' "extra": {value}}}').encode(), '非有限')
      for value in ('NaN', 'Infinity', '-Infinity', '1e999')),
])
def test_rejects_duplicate_keys_and_nonfinite(tmp_path, content, message):
    source = _tasks(tmp_path, A)
    (tmp_path / 'src.json').write_bytes(content)
    source['expected_sha256'] = hashlib.sha256(content).hexdigest()
    with pytest.raises(ValueError, match=message):
        build_exclusion_manifest([source])
