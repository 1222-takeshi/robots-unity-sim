"""最終位置照合を、実出典・登録値を含まない合成ファイルで検証する。"""

import hashlib
import json

import pytest

from so101_rl_env import discarded_tasks as dt
from so101_rl_env import final_position_check as fc
from so101_rl_env import position_reservations as pr
from so101_rl_env.exclusion_manifest import build_exclusion_manifest

A, B, C, D, E = ([0.2, 0.01 * i, 0.02] for i in range(1, 6))


def _write(path, data):
    path.write_text(json.dumps(data), encoding='utf-8')
    return path


def _fixture(tmp_path, existing=(A, B), discarded=(C,), reserved=None):
    """既存出典・墓標台帳・マニフェスト・予約台帳の合成一式を作る。"""
    source = _write(tmp_path / 'existing.json',
                    {'tasks': [{'block_pos': p} for p in existing]})
    tombstones = tmp_path / 'discarded.json'
    dt.record_tasks(tombstones, [
        {'task_id': f't{i}', 'block_pos': p, 'origin': '合成',
         'purpose': '確認'} for i, p in enumerate(discarded)])
    manifest = build_exclusion_manifest([
        {'source_id': '既存', 'path': source, 'expected_key': 'tasks',
         'expected_sha256': hashlib.sha256(
             source.read_bytes()).hexdigest(),
         'expected_rows': len(existing)},
        dt.ledger_source(tombstones, '墓標')])
    paths = {'manifest': _write(tmp_path / 'manifest.json', manifest),
             'discarded': tombstones, 'existing': source,
             'reservations': tmp_path / 'reservations.json'}
    pr.reserve(paths['reservations'], reserved or [
        {'reservation_id': 'b1', 'purpose': '回復', 'group_id': 'b1',
         'block_pos': D},
        {'reservation_id': 'c1', 'purpose': '複数指示', 'group_id': '盤面',
         'block_pos': E},
        {'reservation_id': 'c2', 'purpose': '複数指示', 'group_id': '盤面',
         'block_pos': E}], set())
    return paths


def _verify(paths, **override):
    options = {
        'source_paths': {'既存': paths['existing'],
                         '墓標': paths['discarded']},
        'discarded_source_id': '墓標',
        'disjoint_source_pairs': [('既存', '墓標')],
        'expected_counts': {
            'excluded_positions': 3, 'discarded_rows': 1,
            'reservation_rows': 3, 'reservation_positions': 2,
            'reservation_rows_by_purpose': {'回復': 1, '複数指示': 2},
            'reservation_positions_by_purpose': {'回復': 1, '複数指示': 1}}}
    return fc.verify_final_positions(
        paths['manifest'], paths['reservations'],
        **{**options, **override})


def _edit(path, change):
    data = json.loads(path.read_text(encoding='utf-8'))
    change(data)
    _write(path, data)


def test_accepts_consistent_files_and_reports_fingerprints(tmp_path):
    paths = _fixture(tmp_path)
    result = _verify(paths)
    # 同一盤面グループの複数指示は位置を共有でき、行数と位置数は別に数える。
    assert result['reservation_rows'] == 3
    assert result['reservation_positions'] == 2

    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()
    assert result['sha256'] == {
        'manifest': digest(paths['manifest']),
        'reservations': digest(paths['reservations']),
        'sources': {'既存': digest(paths['existing']),
                    '墓標': digest(paths['discarded'])}}


def test_rejects_reservation_colliding_with_exclusion(tmp_path):
    paths = _fixture(tmp_path, reserved=[
        {'reservation_id': 'x', 'purpose': '回復', 'group_id': 'x',
         'block_pos': [A[0] + 1e-12, *A[1:]]}])
    with pytest.raises(ValueError, match='除外対象と衝突'):
        _verify(paths)


def test_rejects_ownership_conflict_in_stored_ledger(tmp_path):
    paths = _fixture(tmp_path)
    _edit(paths['reservations'], lambda d: d['tasks'].append(
        {'reservation_id': 'x', 'purpose': '回復', 'group_id': '別',
         'block_pos': E}))
    with pytest.raises(ValueError, match='予約済み'):
        _verify(paths)


def test_disjoint_sources_are_caller_selected(tmp_path):
    # 既存と墓標が同一位置を持つ一式は、排他指定時のみ拒否される。
    paths = _fixture(tmp_path, discarded=(B,))
    counts = {'excluded_positions': 2, 'discarded_rows': 1,
              'reservation_rows': 3, 'reservation_positions': 2,
              'reservation_rows_by_purpose': {'回復': 1, '複数指示': 2},
              'reservation_positions_by_purpose': {'回復': 1, '複数指示': 1}}
    with pytest.raises(ValueError, match='共有しています'):
        _verify(paths, expected_counts=counts)
    assert _verify(paths, disjoint_source_pairs=[],
                   expected_counts=counts)['excluded_positions'] == 2


@pytest.mark.parametrize('change, message', [
    (lambda d: d['positions'].append(d['positions'][0]), '重複しています'),
    (lambda d: d['sources'][0].update(rows=3), '申告件数'),
    (lambda d: d['sources'][0].update(unique_positions=1), '申告件数'),
    (lambda d: d['positions'][0]['occurrences'].append(
        {'source_id': '既存', 'row': 1}), '行 1 が重複'),
    (lambda d: d['positions'][0].update(
        position=[d['positions'][0]['position'][0] + 1e-12,
                  *d['positions'][0]['position'][1:]]), '丸め済み'),
    (lambda d: d.update(extra=1), '形式が不正'),
])
def test_rejects_inconsistent_manifest(tmp_path, change, message):
    paths = _fixture(tmp_path)
    _edit(paths['manifest'], change)
    with pytest.raises(ValueError, match=message):
        _verify(paths)


def test_rejects_stale_or_unlinked_tombstones(tmp_path):
    paths = _fixture(tmp_path)
    dt.record_result(paths['discarded'], 't0', 'failed')
    with pytest.raises(ValueError, match='指紋がマニフェストと一致しません'):
        _verify(paths)


def test_rejects_tombstone_position_not_linked_row_by_row(tmp_path):
    paths = _fixture(tmp_path)

    def move_tombstone(data):
        entry = next(e for e in data['positions']
                     if e['occurrences'][0]['source_id'] == '墓標')
        entry['position'] = [0.3, 0.0, 0.02]

    _edit(paths['manifest'], move_tombstone)
    with pytest.raises(ValueError, match='行単位で連携していません'):
        _verify(paths)


def test_rejects_source_changed_after_manifest(tmp_path):
    paths = _fixture(tmp_path)
    _edit(paths['existing'],
          lambda d: d['tasks'].append({'block_pos': D}))
    with pytest.raises(ValueError, match='指紋がマニフェストと一致しません'):
        _verify(paths)
    with pytest.raises(ValueError, match='過不足なく'):
        _verify(paths, source_paths={'墓標': paths['discarded']})


@pytest.mark.parametrize('override, message', [
    ({'discarded_source_id': '無い'}, '出典がありません'),
    ({'disjoint_source_pairs': [('既存', '既存')]}, '重複のない出典の組'),
    ({'disjoint_source_pairs': [('既存', '無い')]}, '未知の出典'),
    ({'expected_counts': {}}, '過不足'),
])
def test_rejects_invalid_configuration(tmp_path, override, message):
    with pytest.raises(ValueError, match=message):
        _verify(_fixture(tmp_path), **override)


@pytest.mark.parametrize('key, value', [
    ('excluded_positions', 4), ('discarded_rows', 0),
    ('reservation_rows', 2), ('reservation_positions', 3),
    ('reservation_rows_by_purpose', {'回復': 3}),
    ('reservation_positions_by_purpose', {'回復': 1, '複数指示': 2}),
    ('excluded_positions', True),
])
def test_rejects_wrong_expected_counts(tmp_path, key, value):
    counts = {'excluded_positions': 3, 'discarded_rows': 1,
              'reservation_rows': 3, 'reservation_positions': 2,
              'reservation_rows_by_purpose': {'回復': 1, '複数指示': 2},
              'reservation_positions_by_purpose': {'回復': 1,
                                                   '複数指示': 1},
              key: value}
    with pytest.raises(ValueError):
        _verify(_fixture(tmp_path), expected_counts=counts)


def test_rejects_duplicate_json_keys_and_missing_files(tmp_path):
    paths = _fixture(tmp_path)
    text = paths['manifest'].read_text(encoding='utf-8')
    paths['manifest'].write_text(
        '{"schema_version": 1, ' + text[1:], encoding='utf-8')
    with pytest.raises(ValueError, match='重複'):
        _verify(paths)
    paths['reservations'] = tmp_path / 'missing.json'
    with pytest.raises(ValueError, match='読み取れません'):
        _verify(paths)
