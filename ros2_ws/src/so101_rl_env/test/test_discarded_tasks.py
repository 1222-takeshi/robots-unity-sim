"""discarded_tasks の記録・再開・拒否条件と除外マニフェスト連携のテスト。"""

from concurrent.futures import ThreadPoolExecutor
import json
from unittest.mock import Mock

import pytest

from so101_rl_env import discarded_tasks as dt
from so101_rl_env.collect_vla2 import position_key
from so101_rl_env.exclusion_manifest import (build_exclusion_manifest,
                                             excluded_position_keys)

A, B, C, D = ([0.2, y, 0.02] for y in (0.01, 0.02, 0.03, 0.04))


def _task(task_id, block_pos=A, **override):
    return {'task_id': task_id, 'block_pos': block_pos,
            'origin': 'synthetic', 'purpose': 'TA6', **override}


@pytest.fixture
def ledger(tmp_path):
    path = tmp_path / 'ledger.json'
    dt.record_tasks(path, [_task('a')])
    return path


def test_every_status_is_excluded_and_old_source_goes_stale(ledger):
    dt.record_tasks(ledger, [_task('b', B), _task('c', C), _task('d', D)])
    for task_id, status in zip('bcd', dt.FINAL_STATUSES):
        dt.record_result(ledger, task_id, status)
    source = dt.ledger_source(ledger, 'ta')
    assert excluded_position_keys(build_exclusion_manifest([source])) == {
        position_key(p) for p in (A, B, C, D)}
    dt.record_result(ledger, 'a', 'aborted')
    with pytest.raises(ValueError, match='指紋'):
        build_exclusion_manifest([source])


def test_resume_keeps_bytes_and_rejects_rewrite(ledger):
    done = dt.record_result(ledger, 'a', 'failed')
    before = ledger.read_bytes()
    assert dt.record_result(ledger, 'a', 'failed') == done
    assert dt.record_tasks(ledger, [_task('a'), _task('a')]) == [done, done]
    for task_id, status in (('a', 'succeeded'), ('a', 'recorded'),
                            ('missing', 'failed')):
        with pytest.raises(ValueError):
            dt.record_result(ledger, task_id, status)
    assert ledger.read_bytes() == before


def test_reused_position_list_is_copied(ledger):
    def generate():
        position = list(B)
        yield _task('b', position)
        position[:] = C
        yield _task('c', position)

    rows = dt.record_tasks(ledger, generate())
    assert [row['block_pos'] for row in rows] == [B, C]


@pytest.mark.parametrize('bad', [
    # 除外判定の丸めでは同じ位置でも、同じ ID の内容としては別。
    _task('a', [0.200000000001, 0.01, 0.02]),
    _task('a', origin='other'), _task('a', purpose='TA7'),
    _task('new', B),  # バッチ内の衝突
    _task(''), _task('x', status='failed'), None,
    _task('x', [0, 0, True]), _task('x', [0, 0, float('nan')]),
])
def test_one_bad_task_rejects_whole_batch(ledger, bad):
    before = ledger.read_bytes()
    with pytest.raises(ValueError):
        dt.record_tasks(ledger, [_task('new'), bad])
    assert ledger.read_bytes() == before


@pytest.mark.parametrize('tasks', [[], None, '', {}])
def test_bad_batch_creates_no_ledger(tmp_path, tasks):
    with pytest.raises(ValueError, match='tasks'):
        dt.record_tasks(tmp_path / 'ledger.json', tasks)
    assert not list(tmp_path.iterdir())


ROW = _task('a', status='recorded')


@pytest.mark.parametrize('version, rows', [
    (2, []), (1, {}), (1, [ROW, ROW]), (1, [dict(ROW, status='done')]),
    (1, [dict(ROW, block_pos=[0, 0])])])
def test_broken_ledger_is_never_overwritten(ledger, version, rows):
    content = json.dumps({'schema_version': version, 'tasks': rows})
    ledger.write_text(content)
    with pytest.raises(ValueError):
        dt.record_tasks(ledger, [_task('b')])
    with pytest.raises(ValueError):
        dt.ledger_source(ledger, 'ta')
    assert ledger.read_text() == content


def test_failed_replace_keeps_old_ledger(ledger, monkeypatch):
    before = ledger.read_bytes()
    monkeypatch.setattr(dt.os, 'replace', Mock(side_effect=OSError))
    with pytest.raises(OSError):
        dt.record_tasks(ledger, [_task('b', B)])
    assert ledger.read_bytes() == before
    assert len(list(ledger.parent.iterdir())) == 2  # 台帳と .lock のみ


def test_concurrent_records_are_not_lost(ledger):
    with ThreadPoolExecutor(4) as executor:
        list(executor.map(
            lambda i: dt.record_tasks(ledger, [_task(f't{i}')]), range(8)))
    assert dt.ledger_source(ledger, 'ta')['expected_rows'] == 9


_ROW_JSON = ('{"task_id": "a", "block_pos": [0.2, 0.01, 0.02], '
             '"origin": "synthetic", "purpose": "TA6", '
             '"status": "recorded"}')


@pytest.mark.parametrize('content, message', [
    (f'{{"schema_version": 1, "tasks": [], "tasks": [{_ROW_JSON}]}}',
     '重複'),
    ('{"schema_version": 1, "tasks": ['
     + _ROW_JSON.replace('"status":', '"status": "failed", "status":')
     + ']}', '重複'),
    *((f'{{"schema_version": 1, "tasks": ['
        f'{_ROW_JSON.replace("0.02]", value + "]")} ]}}', '非有限')
      for value in ('NaN', 'Infinity', '-Infinity', '1e999')),
])
def test_duplicate_keys_and_nonfinite_never_overwrite(ledger, content,
                                                      message):
    ledger.write_text(content)
    with pytest.raises(ValueError, match=message):
        dt.record_tasks(ledger, [_task('b', B)])
    with pytest.raises(ValueError, match=message):
        dt.ledger_source(ledger, 'ta')
    assert ledger.read_text() == content
