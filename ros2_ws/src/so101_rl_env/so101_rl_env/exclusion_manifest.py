"""使用済みの初期位置を、出典と行番号つきでまとめる除外マニフェスト。"""

import hashlib
import json
import math
import os
from pathlib import Path
import re

import numpy as np

from .collect_vla2 import position_key

SCHEMA_VERSION = 1
SOURCE_KEYS = ('tasks', 'episodes')


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        _require(key not in result, f'JSON キーが重複しています: {key}')
        result[key] = value
    return result


def _reject_constant(value):
    raise ValueError(f'非有限の JSON 定数です: {value}')


def _finite_float(value):
    result = float(value)
    _require(math.isfinite(result), f'非有限の JSON 数値です: {value}')
    return result


def _strict_json_loads(content):
    """重複キー（入れ子含む）と非有限の定数・数値を拒否して読む。"""
    return json.loads(content, object_pairs_hook=_unique_object,
                      parse_constant=_reject_constant,
                      parse_float=_finite_float)


def _coordinate_key(value, label):
    """3 つの有限な数値であることを確かめて位置キーを返す。"""
    _require(isinstance(value, list) and len(value) == 3
             and all(type(v) in (int, float) for v in value),
             f'{label}: 位置は 3 つの数値が必要です')
    try:
        # 丸めで桁あふれした値は inf になり、下の検査で拒否される。
        with np.errstate(over='ignore'):
            key = position_key([float(v) for v in value])
    except OverflowError as error:
        raise ValueError(f'{label}: 位置が大きすぎます') from error
    _require(all(map(math.isfinite, key)), f'{label}: 位置が有限ではありません')
    return key


def _load_source(source):
    """出典 1 件を検証して読み、(記録, 行順の位置キー列) を返す。"""
    source_id = source['source_id']
    label = f'出典 {source_id}'
    path, key, sha256, rows = map(source.get, (
        'path', 'expected_key', 'expected_sha256', 'expected_rows'))
    _require(isinstance(path, (str, os.PathLike)), f'{label}: path が不正です')
    _require(key in SOURCE_KEYS, f'{label}: expected_key が不正です: {key!r}')
    _require(isinstance(sha256, str)
             and re.fullmatch(r'[0-9a-fA-F]{64}', sha256),
             f'{label}: expected_sha256 は 64 桁の 16 進です')
    _require(type(rows) is int and rows >= 0,
             f'{label}: expected_rows は 0 以上の整数です')
    # 照合した内容と解析する内容がずれないよう、読み取りは 1 回にする。
    try:
        content = Path(path).read_bytes()
    except OSError as error:
        raise ValueError(f'{label}: 読み取れません: {error}') from error
    actual = hashlib.sha256(content).hexdigest()
    _require(actual == sha256.lower(), f'{label}: 指紋が一致しません: {actual}')
    try:
        data = _strict_json_loads(content)
    except ValueError as error:
        raise ValueError(f'{label}: JSON が不正です: {error}') from error
    entries = data.get(key) if isinstance(data, dict) else None
    _require(isinstance(entries, list), f'{label}: リスト {key!r} がありません')
    _require(len(entries) == rows,
             f'{label}: 件数が一致しません: {len(entries)} != {rows}')
    keys = []
    for row, entry in enumerate(entries):
        _require(isinstance(entry, dict), f'{label}: 行 {row} が辞書ではありません')
        keys.append(_coordinate_key(
            entry.get('block_pos'), f'{label}: 行 {row} の block_pos'))
    return {'source_id': source_id, 'path': str(path), 'key': key,
            'sha256': actual, 'rows': rows,
            'unique_positions': len(set(keys))}, keys


def build_exclusion_manifest(sources):
    """出典の列から版つきのマニフェストを作る。不正があれば ValueError。

    各出典は source_id・path・expected_key・expected_sha256・
    expected_rows を持つ辞書。位置はキー順、出現は出典の入力順と行順。
    """
    sources = list(sources)
    _require(sources, '出典がありません')
    records, occurrences = {}, {}
    for index, source in enumerate(sources):
        source_id = (source.get('source_id')
                     if isinstance(source, dict) else None)
        _require(isinstance(source_id, str) and source_id,
                 f'{index} 番目の出典に source_id がありません')
        _require(source_id not in records,
                 f'出典 {source_id}: source_id が重複しています')
        records[source_id], keys = _load_source(source)
        for row, key in enumerate(keys):
            occurrences.setdefault(key, []).append(
                {'source_id': source_id, 'row': row})
    return {
        'schema_version': SCHEMA_VERSION,
        'sources': list(records.values()),
        'positions': [{'position': list(key), 'occurrences': occurrences[key]}
                      for key in sorted(occurrences)],
    }


def excluded_position_keys(manifest):
    """CandidatePool の excluded_positions に渡す位置キーの集合を返す。"""
    _require(isinstance(manifest, dict), 'マニフェストが辞書ではありません')
    version = manifest.get('schema_version')
    _require(type(version) is int and version == SCHEMA_VERSION,
             f'未対応のマニフェストの版です: {version!r}')
    positions = manifest.get('positions')
    _require(isinstance(positions, list),
             'マニフェストに positions のリストがありません')
    keys = set()
    for index, entry in enumerate(positions):
        value = entry.get('position') if isinstance(entry, dict) else None
        keys.add(_coordinate_key(value, f'positions[{index}]'))
    return keys
