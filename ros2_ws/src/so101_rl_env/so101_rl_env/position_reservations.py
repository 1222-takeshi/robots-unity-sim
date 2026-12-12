"""初期位置の予約台帳。棄却候補の再利用を防ぐため、予約は恒久とする。"""

from collections.abc import Iterable, Mapping, Set
import fcntl
import hashlib
import json
import os
from pathlib import Path
from tempfile import mkstemp

from .exclusion_manifest import (_coordinate_key, _require,
                                 _strict_json_loads)

SCHEMA_VERSION = 1
TEXT_KEYS = ('reservation_id', 'purpose', 'group_id')
ROW_KEYS = {*TEXT_KEYS, 'block_pos'}


def _row_key(row, label):
    _require(isinstance(row, dict) and set(row) == ROW_KEYS,
             f'{label}: 項目が過不足しています')
    for field in TEXT_KEYS:
        _require(isinstance(row[field], str) and row[field].strip(),
                 f'{label}: {field} は空でない文字列が必要です')
    return _coordinate_key(row['block_pos'], f'{label}: block_pos')


def _claim(owners, key, row):
    owner = (row['purpose'], row['group_id'])
    _require(owners.setdefault(key, owner) == owner,
             f'位置 {key} は別の用途またはグループで予約済みです')


def _parse(content):
    """台帳を検証し、行順の ID 索引と位置の所有者を返す。"""
    try:
        data = _strict_json_loads(content)
    except ValueError as error:
        raise ValueError(f'台帳の JSON が不正です: {error}') from error
    _require(isinstance(data, dict)
             and set(data) == {'schema_version', 'tasks'}
             and isinstance(data['tasks'], list), '台帳の形式が不正です')
    version = data['schema_version']
    _require(type(version) is int and version == SCHEMA_VERSION,
             f'未対応の台帳の版です: {version!r}')
    rows, owners = {}, {}
    for index, row in enumerate(data['tasks']):
        key = _row_key(row, f'台帳の行 {index}')
        rid = row['reservation_id']
        _require(rid not in rows, f'台帳の reservation_id が重複しています: {rid}')
        _claim(owners, key, row)
        rows[rid] = row
    return rows, owners


def _validate_request(reservations, excluded_keys):
    """入力を検証し、キー付きの予約行と正規化した除外キーを返す。"""
    _require(isinstance(excluded_keys, Set), 'excluded_keys は集合が必要です')
    normalized_keys = set()
    for key in excluded_keys:
        _require(isinstance(key, tuple),
                 'excluded_keys の要素は tuple が必要です')
        normalized_keys.add(_coordinate_key(list(key), 'excluded_keys'))
    _require(isinstance(reservations, Iterable)
             and not isinstance(reservations, (str, bytes, Mapping)),
             'reservations は予約の列が必要です')
    pending = []
    for index, row in enumerate(reservations):
        key = _row_key(row, f'予約 {index}')
        pending.append((key, {**row, 'block_pos': list(row['block_pos'])}))
    _require(pending, 'reservations が空です')
    return pending, normalized_keys


def _load(path):
    """台帳を読む。台帳がなければ空とする。"""
    try:
        return _parse(path.read_bytes())
    except FileNotFoundError:
        return {}, {}


def _merge(rows, owners, pending, excluded_keys):
    """予約を判定してメモリ上の台帳へ足し、入力順に行を返す。"""
    result = []
    for key, row in pending:
        rid = row['reservation_id']
        if rid in rows:
            _require(rows[rid] == row,
                     f'同じ reservation_id で内容が異なります: {rid}')
        else:
            _require(key not in excluded_keys, f'位置 {key} は除外対象です')
            _claim(owners, key, row)
            rows[rid] = row
        stored = rows[rid]
        result.append({**stored, 'block_pos': stored['block_pos'].copy()})
    return result


def check_reservations(path, reservations, excluded_keys):
    """``reserve`` が今の台帳で受け付けるかを、書き込まずに検査する。

    判定と ValueError は ``reserve`` と同じ。台帳もロックファイルも
    作成・変更しない。施錠も予約の確保もしないため、検査後の並行
    書き込みとの競合は防げず、後の ``reserve`` は失敗し得る。
    """
    pending, excluded_keys = _validate_request(reservations, excluded_keys)
    rows, owners = _load(Path(path).expanduser().resolve())
    _merge(rows, owners, pending, excluded_keys)


def reserve(path, reservations, excluded_keys):
    """予約を一括で記録し、入力順に行を返す。不正・衝突は ValueError。

    位置の同一性は既存の小数 9 桁丸めキーで判定し、近傍判定はしない。
    同じ用途・グループの指示は位置を共有できる。既存 ID の再予約は
    丸め前の内容が同じなら許可し、その場合は除外キーも照合しない。
    """
    pending, excluded_keys = _validate_request(reservations, excluded_keys)

    path = Path(path).expanduser().resolve()
    # 台帳の inode は置き換えで変わるため、隣のファイルを施錠する。
    with open(f'{path}.lock', 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        rows, owners = _load(path)
        before = len(rows)
        result = _merge(rows, owners, pending, excluded_keys)
        if len(rows) != before:
            data = {'schema_version': SCHEMA_VERSION,
                    'tasks': list(rows.values())}
            handle, temporary = mkstemp(dir=path.parent)
            try:
                with open(handle, 'w', encoding='utf-8') as out:
                    json.dump(data, out, ensure_ascii=False, indent=2)
                    out.flush()
                    os.fsync(out.fileno())
                os.replace(temporary, path)
            finally:
                Path(temporary).unlink(missing_ok=True)
        # 前回の置き換え後に同期が失敗していれば、再予約でも同期する。
        directory = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    return result


def ledger_source(path, source_id):
    """同じ読み取りバイト列から除外マニフェストの出典を作る。"""
    _require(isinstance(source_id, str) and source_id, 'source_id がありません')
    path = Path(path).expanduser().resolve()
    content = path.read_bytes()
    return {'source_id': source_id, 'path': str(path), 'expected_key': 'tasks',
            'expected_sha256': hashlib.sha256(content).hexdigest(),
            'expected_rows': len(_parse(content)[0])}
