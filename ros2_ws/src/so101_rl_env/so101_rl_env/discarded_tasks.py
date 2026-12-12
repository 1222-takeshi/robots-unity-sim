"""受入確認で破棄するタスクの墓標台帳。状態に関係なく全行が除外対象。"""

from collections.abc import Iterable, Mapping
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
from tempfile import mkstemp

from .exclusion_manifest import (_coordinate_key, _require,
                                 _strict_json_loads)

SCHEMA_VERSION = 1
FINAL_STATUSES = ('succeeded', 'failed', 'aborted')
TEXT_KEYS = ('task_id', 'origin', 'purpose')
ROW_KEYS = {*TEXT_KEYS, 'block_pos', 'status'}


def _check_row(row, label):
    _require(isinstance(row, dict) and set(row) == ROW_KEYS,
             f'{label}: 項目が過不足しています')
    for key in TEXT_KEYS:
        _require(isinstance(row[key], str) and row[key].strip(),
                 f'{label}: {key} は空でない文字列が必要です')
    _require(row['status'] in ('recorded', *FINAL_STATUSES),
             f'{label}: status が不正です: {row["status"]!r}')
    _coordinate_key(row['block_pos'], f'{label}: block_pos')


def _parse(content):
    """台帳のバイト列を検証し、task_id から行への辞書（行順）を返す。"""
    data = _strict_json_loads(content)
    _require(isinstance(data, dict)
             and set(data) == {'schema_version', 'tasks'}
             and isinstance(data['tasks'], list), '台帳の形式が不正です')
    version = data['schema_version']
    _require(type(version) is int and version == SCHEMA_VERSION,
             f'未対応の台帳の版です: {version!r}')
    rows = {}
    for index, row in enumerate(data['tasks']):
        _check_row(row, f'台帳の行 {index}')
        _require(row['task_id'] not in rows,
                 f'台帳の task_id が重複しています: {row["task_id"]}')
        rows[row['task_id']] = row
    return rows


@contextmanager
def _update(path):
    """ロック中に台帳を読み、変更があれば原子的に置き換える。"""
    path = Path(path).expanduser().resolve()
    # 台帳は置き換えで inode が変わるため、隣の .lock ファイルを施錠する。
    with open(f'{path}.lock', 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            rows = _parse(path.read_bytes())
        except FileNotFoundError:
            rows = {}
        before = [dict(row) for row in rows.values()]
        yield rows
        # 変更がなければ書かず、台帳の指紋を保つ。
        if list(rows.values()) != before:
            data = {'schema_version': SCHEMA_VERSION, 'tasks': [*rows.values()]}
            handle, temporary = mkstemp(dir=path.parent)
            try:
                with open(handle, 'w', encoding='utf-8') as out:
                    json.dump(data, out, ensure_ascii=False, indent=2)
                    out.flush()
                    os.fsync(out.fileno())
                os.replace(temporary, path)
            finally:
                Path(temporary).unlink(missing_ok=True)
        # 置き換えを永続化する。前回ここで失敗した場合に備えて毎回行う。
        directory = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)


def record_tasks(path, tasks):
    """実行前のタスク（task_id・block_pos・origin・purpose）を記録する。

    同じ task_id で内容が厳密に同じなら既存の行を状態ごと返し、違えば拒否。
    別の task_id の同一位置は許す（除外は位置単位で、出現は行ごとに残る）。
    """
    _require(isinstance(tasks, Iterable)
             and not isinstance(tasks, (str, bytes, Mapping)),
             'tasks はタスクの列が必要です')
    new_rows = []
    for index, task in enumerate(tasks):
        label = f'タスク {index}'
        _require(isinstance(task, dict) and 'status' not in task,
                 f'{label}: status を持たない辞書が必要です')
        row = {**task, 'status': 'recorded'}
        _check_row(row, label)
        # 呼び出し側がリストを使い回しても、検証した値が変わらないようにする。
        row['block_pos'] = list(row['block_pos'])
        new_rows.append(row)
    _require(new_rows, 'tasks が空です')
    with _update(path) as rows:
        result = []
        for new in new_rows:
            row = rows.setdefault(new['task_id'], new)
            _require({**row, 'status': 'recorded'} == new,
                     f'同じ task_id で内容が異なります: {new["task_id"]}')
            result.append(dict(row))
    return result


def record_result(path, task_id, status):
    """終端状態を記録する。同じ状態の再記録は冪等、別状態への変更は拒否。"""
    _require(status in FINAL_STATUSES, f'終端の status ではありません: {status!r}')
    with _update(path) as rows:
        _require(isinstance(task_id, str) and task_id in rows,
                 f'未知の task_id です: {task_id!r}')
        row = rows[task_id]
        _require(row['status'] in ('recorded', status),
                 f'{task_id}: {row["status"]} は {status} に変更できません')
        row['status'] = status
    return dict(row)


def ledger_source(path, source_id):
    """除外マニフェストの出典を作る。台帳が変わる（結果記録含む）と失効する。"""
    _require(isinstance(source_id, str) and source_id, 'source_id がありません')
    path = Path(path).expanduser().resolve()
    content = path.read_bytes()
    return {'source_id': source_id, 'path': str(path), 'expected_key': 'tasks',
            'expected_sha256': hashlib.sha256(content).hexdigest(),
            'expected_rows': len(_parse(content))}
