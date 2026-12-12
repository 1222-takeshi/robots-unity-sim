"""生成時の状態を使わず、保存済みファイルだけを再読する最終位置照合。

除外マニフェスト・その全出典・位置予約台帳を読み直し、
出典の指紋と行単位の位置、マニフェスト内の申告件数の再計算、
墓標台帳の機械連携、
指定された出典同士の排他、予約と除外の衝突、期待件数との一致を検査する。
位置の同一性は既存の小数 9 桁丸めキーだけで判定し、近傍判定はしない。
件数・出典・排他範囲に既定値はなく、すべて呼び出し側が明示する。
"""

from collections import Counter
import hashlib
from pathlib import Path
import re

from . import discarded_tasks, position_reservations
from .exclusion_manifest import (SCHEMA_VERSION, SOURCE_KEYS,
                                 _coordinate_key, _require,
                                 _strict_json_loads)

COUNT_KEYS = {'excluded_positions', 'discarded_rows', 'reservation_rows',
              'reservation_positions', 'reservation_rows_by_purpose',
              'reservation_positions_by_purpose'}
SOURCE_FIELDS = {'source_id', 'path', 'key', 'sha256', 'rows',
                 'unique_positions'}


def _read(path, label):
    try:
        return Path(path).read_bytes()
    except (OSError, TypeError, ValueError) as error:
        raise ValueError(f'{label}: 読み取れません: {error}') from error


def _count(value, label):
    _require(type(value) is int and value >= 0,
             f'{label} は 0 以上の整数が必要です')
    return value


def _check_expected(expected):
    _require(isinstance(expected, dict) and set(expected) == COUNT_KEYS,
             'expected_counts の項目が過不足しています')
    for key in COUNT_KEYS:
        if not key.endswith('_by_purpose'):
            _count(expected[key], f'expected_counts[{key!r}]')
            continue
        by_purpose = expected[key]
        _require(isinstance(by_purpose, dict) and all(
            isinstance(k, str) and k.strip() for k in by_purpose),
            f'{key} は用途名をキーとする辞書が必要です')
        for purpose, value in by_purpose.items():
            _count(value, f'{key}[{purpose!r}]')


def _manifest(content):
    """マニフェストを検証し、出典・出典別行位置・全位置を返す。"""
    try:
        data = _strict_json_loads(content)
    except ValueError as error:
        raise ValueError(f'マニフェストの JSON が不正です: {error}') from error
    _require(isinstance(data, dict)
             and set(data) == {'schema_version', 'sources', 'positions'}
             and type(data['schema_version']) is int
             and data['schema_version'] == SCHEMA_VERSION
             and isinstance(data['sources'], list) and data['sources']
             and isinstance(data['positions'], list),
             'マニフェストの形式が不正です')
    sources = {}
    for index, source in enumerate(data['sources']):
        label = f'sources[{index}]'
        _require(isinstance(source, dict) and set(source) == SOURCE_FIELDS,
                 f'{label}: 項目が過不足しています')
        source_id = source['source_id']
        _require(isinstance(source_id, str) and source_id
                 and source_id not in sources,
                 f'{label}: source_id が不正または重複しています')
        _require(isinstance(source['path'], str) and source['path']
                 and isinstance(source['key'], str)
                 and source['key'] in SOURCE_KEYS
                 and isinstance(source['sha256'], str)
                 and re.fullmatch(r'[0-9a-f]{64}', source['sha256']),
                 f'{label}: path・key・sha256 が不正です')
        _count(source['rows'], f'{label} の rows')
        _count(source['unique_positions'], f'{label} の unique_positions')
        sources[source_id] = source
    rows_by_source = {source_id: {} for source_id in sources}
    positions = set()
    for index, entry in enumerate(data['positions']):
        label = f'positions[{index}]'
        _require(isinstance(entry, dict)
                 and set(entry) == {'position', 'occurrences'}
                 and isinstance(entry['occurrences'], list)
                 and entry['occurrences'], f'{label}: 形式が不正です')
        key = _coordinate_key(entry['position'], label)
        _require(list(key) == entry['position'],
                 f'{label}: 位置が丸め済みキーではありません')
        _require(key not in positions, f'{label}: 位置 {key} が重複しています')
        positions.add(key)
        for occurrence in entry['occurrences']:
            _require(isinstance(occurrence, dict)
                     and set(occurrence) == {'source_id', 'row'},
                     f'{label}: 出現の項目が過不足しています')
            source_id, row = occurrence['source_id'], occurrence['row']
            _require(isinstance(source_id, str) and source_id in sources,
                     f'{label}: 未知の出典です: {source_id!r}')
            _require(type(row) is int
                     and 0 <= row < sources[source_id]['rows'],
                     f'{label}: 行番号が出典 {source_id} の範囲外です')
            _require(row not in rows_by_source[source_id],
                     f'出典 {source_id} の行 {row} が重複しています')
            rows_by_source[source_id][row] = key
    for source_id, source in sources.items():
        rows = rows_by_source[source_id]
        _require(len(rows) == source['rows']
                 and len(set(rows.values())) == source['unique_positions'],
                 f'出典 {source_id}: 申告件数が出現の再計算と一致しません')
    return sources, rows_by_source, positions


def _source_contents(sources, rows_by_source, source_paths):
    """全出典を読み直し、指紋・件数・行単位の位置を突き合わせる。"""
    _require(isinstance(source_paths, dict)
             and set(source_paths) == set(sources),
             'source_paths はマニフェストの全出典を過不足なく指す必要があります')
    contents = {}
    for source_id, source in sources.items():
        content = _read(source_paths[source_id], f'出典 {source_id}')
        _require(hashlib.sha256(content).hexdigest() == source['sha256'],
                 f'出典 {source_id}: 指紋がマニフェストと一致しません')
        try:
            data = _strict_json_loads(content)
        except ValueError as error:
            raise ValueError(
                f'出典 {source_id}: JSON が不正です: {error}') from error
        entries = data.get(source['key']) if isinstance(data, dict) else None
        _require(isinstance(entries, list) and len(entries) == source['rows'],
                 f'出典 {source_id}: 件数がマニフェストと一致しません')
        _require(all(isinstance(entry, dict) for entry in entries),
                 f'出典 {source_id}: 行が辞書ではありません')
        _require(rows_by_source[source_id] == {
            row: _coordinate_key(entry.get('block_pos'),
                                 f'出典 {source_id} の行 {row}')
            for row, entry in enumerate(entries)},
            f'出典 {source_id}: 位置が行単位で連携していません')
        contents[source_id] = content
    return contents


def load_verified_exclusion_manifest(manifest_path, *, expected_sha256,
                                     source_paths):
    """除外マニフェストを指紋・内部整合・全出典まで照合して読む。

    最終照合と同じ検証を収集の入口でも使い、マニフェストの
    ``positions`` だけを信じて除外しない。期待指紋と出典ごとの
    実ファイルに既定値はなく、呼び出し側がすべて明示する
    （記録された path には依存しない）。返すのは候補プールへ渡す
    位置キーの集合と、集計へ残す来歴（マニフェストと出典ごとの
    パス・指紋・件数）。不正・不一致はすべて ValueError。
    """
    _require(isinstance(expected_sha256, str)
             and re.fullmatch(r'[0-9a-fA-F]{64}', expected_sha256),
             'expected_sha256 は全 64 桁の 16 進が必要です')
    content = _read(manifest_path, 'manifest')
    actual = hashlib.sha256(content).hexdigest()
    _require(actual == expected_sha256.lower(),
             f'マニフェストの指紋が一致しません: {actual}')
    sources, rows_by_source, positions = _manifest(content)
    _source_contents(sources, rows_by_source, source_paths)
    return positions, {
        'path': str(manifest_path), 'sha256': actual,
        'excluded_positions': len(positions),
        'sources': {source_id: {
            'path': str(source_paths[source_id]),
            **{key: sources[source_id][key] for key in
               ('key', 'sha256', 'rows', 'unique_positions')}}
            for source_id in sorted(sources)}}


def verify_final_positions(manifest_path, reservations_path,
                           *, source_paths, discarded_source_id,
                           disjoint_source_pairs,
                           expected_counts):
    """保存済みファイルを再読して照合し、件数と指紋の要約を返す。

    ``source_paths`` はマニフェストの全出典名から実ファイルへの辞書
    （記録された path には依存しない）、``discarded_source_id`` は
    そのうち墓標台帳である出典、``disjoint_source_pairs`` は位置を
    共有してはならない出典の組の列（共有を許す組は入れない）、
    ``expected_counts`` は除外位置数・墓標行数・予約行数・予約位置数と
    用途別の予約行数・予約位置数を持つ辞書。用途別位置数も必須とし、
    ある用途の位置の潰れを別用途の広がりで相殺できないようにする。
    不正・衝突・不一致はすべて ValueError。
    """
    _check_expected(expected_counts)
    _require(isinstance(disjoint_source_pairs, (list, tuple)) and all(
        isinstance(pair, (list, tuple)) and len(pair) == 2
        and all(isinstance(name, str) for name in pair)
        and pair[0] != pair[1] for pair in disjoint_source_pairs)
        and len({frozenset(pair) for pair in disjoint_source_pairs})
        == len(disjoint_source_pairs),
        'disjoint_source_pairs は重複のない出典の組の列が必要です')
    contents = {label: _read(path, label) for label, path in (
        ('manifest', manifest_path), ('reservations', reservations_path))}
    sources, rows_by_source, excluded = _manifest(contents['manifest'])
    _require(isinstance(discarded_source_id, str)
             and discarded_source_id in sources,
             f'墓標台帳の出典がありません: {discarded_source_id!r}')
    _require(all(name in sources for pair in disjoint_source_pairs
                 for name in pair),
             'disjoint_source_pairs に未知の出典があります')
    for first, second in disjoint_source_pairs:
        shared = (set(rows_by_source[first].values())
                  & set(rows_by_source[second].values()))
        _require(not shared,
                 f'出典 {first} と {second} が位置 {len(shared)} 件を'
                 '共有しています')

    source_contents = _source_contents(sources, rows_by_source, source_paths)
    _require(sources[discarded_source_id]['key'] == 'tasks',
             '墓標台帳の出典記録が不正です')
    discarded = list(discarded_tasks._parse(
        source_contents[discarded_source_id]).values())

    # 台帳の形式検査は共有するが、所有関係と件数はここで再計算する。
    reservations = list(
        position_reservations._parse(contents['reservations'])[0].values())
    owners, positions_by_purpose = {}, {}
    for row in reservations:
        key = _coordinate_key(row['block_pos'], '予約台帳')
        owner = (row['purpose'], row['group_id'])
        _require(owners.setdefault(key, owner) == owner,
                 f'位置 {key} の予約所有者が衝突しています')
        positions_by_purpose.setdefault(row['purpose'], set()).add(key)
    reserved = set(owners)
    _require(not reserved & excluded,
             f'予約位置 {len(reserved & excluded)} 件が除外対象と衝突します')
    summary = {
        'excluded_positions': len(excluded),
        'discarded_rows': len(discarded),
        'reservation_rows': len(reservations),
        'reservation_positions': len(reserved),
        'reservation_rows_by_purpose': dict(sorted(Counter(
            row['purpose'] for row in reservations).items())),
        'reservation_positions_by_purpose': {
            purpose: len(keys) for purpose, keys
            in sorted(positions_by_purpose.items())},
    }
    _require(summary == expected_counts,
             f'件数が期待と一致しません: {summary} != {expected_counts}')
    return {**summary, 'sha256': {
        **{label: hashlib.sha256(content).hexdigest()
           for label, content in contents.items()},
        'sources': {source_id: source['sha256']
                    for source_id, source in sources.items()}}}
