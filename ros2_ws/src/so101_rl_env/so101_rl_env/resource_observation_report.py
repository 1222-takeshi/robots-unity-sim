"""渡された資源観測記録を、合否を付けずに集計する。

実資源の測定、プロセス起動、デタッチ実行の監視、シャード再開そのものは
行わない。デタッチ起動とロックによる状態観測は ``detached_run``、正式・
参考出力の分離は既存のパイプライン側が担い、ここでは再実装しない。
呼び出し側が明示した並行数・描画バックエンド・期待シャードと、全体の
資源標本、シャード試行、完全状態ファイルの記録だけを受け取り、ピーク、
件数、容量、時間の生観測を返す。並行数やバックエンドの正式値、容量
見込み、試料数、閾値・合格線はここに置かず、既定値も持たない。

ピークは全体標本の最大であり、試行ごとのピークの和から並行時の全体
ピークを推定しない。OOM とその他の異常終了の区別、デタッチ状態、
再開元、ファイル容量は渡された記録の申告で、実際にその条件で動いた
こと、再開で済んだ作業を飛ばしたこと、ファイルの中身は検証しない。
構造不正だけを ValueError とし、欠落や異常終了そのものは例外にしない。
"""

import math
import sys

SCHEMA_VERSION = 1
_OUTCOMES = ('completed', 'oom', 'abnormal_exit', 'incomplete')
# detached_run.status が返す observed と同じ語彙。記録の取得自体はしない。
_DETACHED_STATES = ('running', 'finished', 'supervisor_gone')
_KEYS = {
    'sample': {'sample_id', 'vram_bytes', 'ram_bytes'},
    'attempt': {'attempt_id', 'shard_id', 'outcome', 'detached_state',
                'resumed_from_attempt_id', 'render_seconds'},
    'state_file': {'file_id', 'shard_id', 'bytes'},
}


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _sequence(value, name):
    _require(isinstance(value, (list, tuple)), f'{name} には列が必要です')
    return list(value)


def _name(value, name):
    _require(isinstance(value, str) and value.strip(),
             f'{name} は非空文字列が必要です')
    return value


def _bytes(value, name, optional=False):
    if value is None and optional:
        return None
    _require(type(value) is int and value >= 0,
             f'{name} は非負の整数が必要です')
    return value


def _records(value, name, kind, id_key):
    records, seen = [], set()
    for record in _sequence(value, name):
        _require(isinstance(record, dict) and set(record) == _KEYS[kind],
                 f'{name} の各記録は {sorted(_KEYS[kind])} だけが必要です')
        _name(record[id_key], id_key)
        _require(record[id_key] not in seen,
                 f'{name} の {id_key} に重複があります: {record[id_key]}')
        seen.add(record[id_key])
        records.append(dict(record))
    return records


def _shard(record, expected, name):
    _name(record['shard_id'], 'shard_id')
    _require(record['shard_id'] in expected,
             f"{name} に期待外の shard_id があります: {record['shard_id']!r}")


def _render_seconds(value):
    if value is None:
        return None
    _require(type(value) in (int, float) and value >= 0
             and abs(value) <= sys.float_info.max
             and math.isfinite(value) and float(value) == value,
             'render_seconds は非負の有限な数値か None が必要です')
    return float(value)


def _attempts(value, expected):
    attempts, earlier = [], {}
    for record in _records(value, 'shard_attempts', 'attempt', 'attempt_id'):
        _shard(record, expected, 'shard_attempts')
        _require(record['outcome'] in _OUTCOMES,
                 f"outcome が不正です: {record['outcome']!r}")
        _require(record['detached_state'] in _DETACHED_STATES,
                 f"detached_state が不正です: {record['detached_state']!r}")
        source = record['resumed_from_attempt_id']
        if source is not None:
            _name(source, 'resumed_from_attempt_id')
            # 後方参照・自己参照・別シャード参照をまとめて拒否する。
            _require(source in earlier
                     and earlier[source]['shard_id'] == record['shard_id'],
                     'resumed_from_attempt_id は同じシャードの先行試行が必要です')
        record['render_seconds'] = _render_seconds(record['render_seconds'])
        earlier[record['attempt_id']] = record
        attempts.append(record)
    return attempts


def _counts(records, key, values):
    return {value: sum(r[key] == value for r in records) for value in values}


def _render(attempts):
    seconds = [r['render_seconds'] for r in attempts
               if r['render_seconds'] is not None]
    try:
        total = math.fsum(seconds)
    except OverflowError:
        raise ValueError('render_seconds の合計を表現できません') from None
    return {'recorded_count': len(seconds), 'total_seconds': total,
            'max_seconds': max(seconds, default=None)}


def resource_observation_report(*, concurrency, render_backend,
                                expected_shard_ids, resource_samples,
                                shard_attempts, state_files):
    """明示された条件と記録について、資源観測の生集計を返す。

    ``resource_samples`` は全体の標本（VRAM を測らない構成では
    ``vram_bytes`` に None を明示する）、``shard_attempts`` は試行順、
    ``state_files`` は完全状態ファイルごとの容量。期待シャードの欠落と、
    完了試行の無いシャードは観測として残し、期待外シャードの記録は
    集計へ黙って混ぜず拒否する。標本が無い場合のピークは 0 ではなく
    None とし、未測定と使用量 0 を取り違えない。描画時間の合計は記録の
    ある試行の所要の和で、再試行や並行で重なった分も含むため実時間では
    ない。記録が無ければ合計 0 を ``recorded_count`` 0 と併せて読む。
    """
    _require(type(concurrency) is int and concurrency > 0,
             'concurrency は正の整数が必要です')
    _name(render_backend, 'render_backend')
    expected = [_name(v, 'expected_shard_ids')
                for v in _sequence(expected_shard_ids, 'expected_shard_ids')]
    _require(len(set(expected)) == len(expected),
             'expected_shard_ids に重複があります')
    known = set(expected)
    samples = _records(resource_samples, 'resource_samples', 'sample',
                       'sample_id')
    for record in samples:
        _bytes(record['vram_bytes'], 'vram_bytes', optional=True)
        _bytes(record['ram_bytes'], 'ram_bytes')
    attempts = _attempts(shard_attempts, known)
    files = _records(state_files, 'state_files', 'state_file', 'file_id')
    for record in files:
        _shard(record, known, 'state_files')
        _bytes(record['bytes'], 'bytes')
    vram = [r['vram_bytes'] for r in samples if r['vram_bytes'] is not None]
    shards = []
    for shard_id in expected:
        rows = [r for r in attempts if r['shard_id'] == shard_id]
        owned = [r for r in files if r['shard_id'] == shard_id]
        shards.append({
            'shard_id': shard_id,
            'attempt_ids': [r['attempt_id'] for r in rows],
            'outcome_counts': _counts(rows, 'outcome', _OUTCOMES),
            'detached_state_counts':
                _counts(rows, 'detached_state', _DETACHED_STATES),
            'resumed_attempt_count':
                sum(r['resumed_from_attempt_id'] is not None for r in rows),
            'render': _render(rows),
            'state_file_count': len(owned),
            'state_file_total_bytes': sum(r['bytes'] for r in owned),
        })
    return {
        'schema_version': SCHEMA_VERSION,
        'concurrency': concurrency,
        'render_backend': render_backend,
        'expected_shard_ids': expected,
        'resource_samples': {
            'count': len(samples), 'vram_recorded_count': len(vram),
            'peak_vram_bytes': max(vram, default=None),
            'peak_ram_bytes': max((r['ram_bytes'] for r in samples),
                                  default=None)},
        'attempts': {
            'count': len(attempts),
            'outcome_counts': _counts(attempts, 'outcome', _OUTCOMES),
            'detached_state_counts':
                _counts(attempts, 'detached_state', _DETACHED_STATES),
            'resumed_attempt_count':
                sum(r['resumed_from_attempt_id'] is not None
                    for r in attempts),
            'render': _render(attempts)},
        'state_files': {
            'count': len(files),
            'total_bytes': sum(r['bytes'] for r in files),
            'max_bytes': max((r['bytes'] for r in files), default=None)},
        'missing_shard_ids': [s['shard_id'] for s in shards
                              if not s['attempt_ids']],
        'shard_ids_without_completed_attempt': [
            s['shard_id'] for s in shards
            if not s['outcome_counts']['completed']],
        'shards': shards,
    }
