"""位置予約の排他・再開・除外マニフェスト連携を合成データで検証する。"""

from concurrent.futures import ThreadPoolExecutor
import json
from threading import Barrier
from unittest.mock import Mock

import pytest

from so101_rl_env import position_reservations as pr
from so101_rl_env.collect_vla2 import position_key
from so101_rl_env.exclusion_manifest import (build_exclusion_manifest,
                                             excluded_position_keys)

A = [0.2, 0.01, 0.02]
NEAR_A = [A[0] + 1e-12, *A[1:]]
B = [0.2, 0.02, 0.02]


def _row(rid, position=A, **override):
    return {'reservation_id': rid, 'purpose': 'c', 'group_id': 'board',
            'block_pos': position, **override}


@pytest.fixture
def ledger(tmp_path):
    path = tmp_path / 'ledger.json'
    pr.reserve(path, [_row('a')], set())
    return path


def test_board_shares_position_and_integrates_with_manifest(ledger):
    rows = [_row(rid) for rid in 'abc']
    assert pr.reserve(ledger, rows, frozenset()) == rows
    source = pr.ledger_source(ledger, '予約')
    manifest = build_exclusion_manifest([source])
    keys = excluded_position_keys(manifest)
    assert keys == {position_key(A)}
    assert manifest['positions'][0]['occurrences'] == [
        {'source_id': '予約', 'row': i} for i in range(3)]
    before = ledger.read_bytes()
    assert pr.reserve(ledger, rows, keys) == rows
    with pytest.raises(ValueError, match='除外対象'):
        pr.reserve(ledger, [_row('unrecorded')], {tuple(NEAR_A)})
    assert ledger.read_bytes() == before
    nearby = _row('other', [A[0] + 1e-9, *A[1:]], group_id='other')
    assert pr.reserve(ledger, [nearby], keys) == [nearby]
    with pytest.raises(ValueError, match='指紋'):
        build_exclusion_manifest([source])


@pytest.mark.parametrize('batch, message', [
    ([_row('x', B), _row('y', purpose='b')], '予約済み'),
    ([_row('x', B), _row('y', group_id='other')], '予約済み'),
    ([_row('x', B), _row('y', NEAR_A, group_id='other')], '予約済み'),
    ([_row('x', B), _row('y', B, group_id='other')], '予約済み'),
    ([_row('x', B), _row('a', NEAR_A)], '内容が異なります'),
    ([_row('x', B), _row('x')], '内容が異なります'),
    ([_row('x', B), _row('y', purpose='')], '文字列'),
])
def test_rejects_entire_batch(ledger, batch, message):
    before = ledger.read_bytes()
    with pytest.raises(ValueError, match=message):
        pr.reserve(ledger, batch, set())
    assert ledger.read_bytes() == before


@pytest.mark.parametrize('rows, keys', [
    ([], set()), (None, set()), ({}, set()), ([None], set()),
    ([_row('')], set()), ([_row('x', group_id=3)], set()),
    ([_row('x', extra='extra')], set()), ([_row('x', [0, 0, True])], set()),
    ([_row('x')], [position_key(A)]),
    ([_row('x')], {('x',)}), ([_row('x')], {(0., 0., float('inf'))}),
    ([_row('x')], {(0, 0, True)}), ([_row('x')], {(0, 0, 1e308)}),
])
def test_invalid_input_creates_no_ledger(tmp_path, rows, keys):
    with pytest.raises(ValueError):
        pr.reserve(tmp_path / 'ledger.json', rows, keys)
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('content', [
    '{', '{}', '{"schema_version": 1, "tasks": [], "extra": 1}',
    *(json.dumps({'schema_version': version, 'tasks': rows})
      for version, rows in [
          (2, []), (True, []), (1, {}), (1, [_row('a'), _row('a')]),
          (1, [_row('a', extra=True)]), (1, [{'reservation_id': 'a'}]),
          (1, [_row('a', [0, 0, float('inf')])]),
          (1, [_row('a'), _row('x', NEAR_A, purpose='b')]),
      ]),
])
def test_broken_ledger_is_never_overwritten(ledger, content):
    ledger.write_text(content)
    with pytest.raises(ValueError):
        pr.reserve(ledger, [_row('b', B)], set())
    with pytest.raises(ValueError):
        pr.ledger_source(ledger, '予約')
    assert ledger.read_text() == content


def test_failed_replace_keeps_old_ledger(ledger, monkeypatch):
    before = ledger.read_bytes()
    monkeypatch.setattr(pr.os, 'replace', Mock(side_effect=OSError))
    with pytest.raises(OSError):
        pr.reserve(ledger, [_row('b', B)], set())
    assert ledger.read_bytes() == before
    assert len(list(ledger.parent.iterdir())) == 2


def test_concurrent_conflict_allows_only_one(tmp_path):
    path = tmp_path / 'ledger.json'
    start = Barrier(2)

    def attempt(row):
        start.wait(timeout=5)
        try:
            return pr.reserve(path, [row], set())
        except ValueError as error:
            assert '予約済み' in str(error)

    batch = [_row('a'), _row('b', purpose='b')]
    with ThreadPoolExecutor(2) as executor:
        results = list(executor.map(attempt, batch))
    winners = [rows for rows in results if rows is not None]
    assert winners == [json.loads(path.read_bytes())['tasks']]


def test_reused_position_list_is_copied(tmp_path):
    def generate():
        position = list(A)
        yield _row('a', position)
        position[:] = B
        yield _row('b', position, group_id='other')

    path = tmp_path / 'ledger.json'
    assert pr.reserve(path, generate(), set()) == [
        _row('a'), _row('b', B, group_id='other')]
    first, second = pr.reserve(path, [_row('c'), _row('c')], set())
    first['group_id'] = 'modified'
    first['block_pos'][0] = 0
    assert second == _row('c')
    assert json.loads(path.read_bytes())['tasks'][-1] == _row('c')


_ROW_JSON = ('{"reservation_id": "a", "purpose": "c", '
             '"group_id": "board", "block_pos": [0.2, 0.01, 0.02]}')


@pytest.mark.parametrize('content, message', [
    (f'{{"schema_version": 1, "tasks": [], "tasks": [{_ROW_JSON}]}}',
     '重複'),
    ('{"schema_version": 1, "tasks": ['
     + _ROW_JSON.replace('"purpose":', '"purpose": "b", "purpose":')
     + ']}', '重複'),
    *((f'{{"schema_version": 1, "tasks": ['
        f'{_ROW_JSON.replace("0.02]", value + "]")} ]}}', '非有限')
      for value in ('NaN', 'Infinity', '-Infinity', '1e999')),
])
def test_duplicate_keys_and_nonfinite_never_overwrite(ledger, content,
                                                      message):
    ledger.write_text(content)
    with pytest.raises(ValueError, match=message):
        pr.reserve(ledger, [_row('b', B)], set())
    with pytest.raises(ValueError, match=message):
        pr.ledger_source(ledger, '予約')
    assert ledger.read_text() == content
