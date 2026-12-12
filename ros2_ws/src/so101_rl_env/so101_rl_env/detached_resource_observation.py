"""デタッチ実行の記録と状態ファイル実体から、資源の生観測を組み立てる。

resource_observation_report が申告値で受け取る detached_state と状態
ファイルの bytes を、``detached_run.status`` の observed と実体の
バイト数に置き換えて、集計は既存の報告に任せる。outcome は呼び出し側の
明示のままで、exit_code から推測も照合もせず、OOM などを区別しない。
返すのは生観測だけで、合否・完了・登録可否や TA13 の合格は判定しない。

並行数、シャード数と分割の登録方法、描画バックエンドの正式値、保存の
配置と形式、試料数、許容値、容量見込みは固定せず、実資源の測定、起動、
再開、登録はしない。

限界: output_dir と試行の対応は呼び出し側の申告で、記録がその試行の
ものである証明はない。指紋は読んだバイト列を示すだけで、一致は真正性を
意味しない。status は呼び出した時点、状態ファイルは読み取った時点の
観測で、互いに同じ瞬間ではない。status はロックの観測のために起動
ロックファイルを追記モードで開き（確認の直後に消えていれば作成し得る）、
空いていれば一瞬だけ取得するため、同時に起動する実行が二重起動として
拒否され得る。
"""

import hashlib
import os
from pathlib import Path

from . import detached_run
from .resource_observation_report import (
    _require, resource_observation_report)

SCHEMA_VERSION = 1
_ATTEMPT_KEYS = {'attempt_id', 'shard_id', 'outcome',
                 'resumed_from_attempt_id', 'render_seconds', 'output_dir'}
_STATE_FILE_KEYS = {'file_id', 'shard_id', 'path'}
_RECORD_FIELDS = ('state', 'exit_code', 'started_utc', 'ended_utc',
                  'observed')


def _resolved(value, name):
    _require(isinstance(value, (str, os.PathLike)),
             f'{name} は str か os.PathLike が必要です')
    text = os.fspath(value)
    _require(isinstance(text, str) and text,
             f'{name} は空でない文字列のパスが必要です')
    try:
        return Path(text).expanduser().resolve()
    except (OSError, RuntimeError) as error:
        raise ValueError(f'{name} を解決できません: {text}') from error


def _copied(value, name, keys, path_key):
    """形を検査し、パスを解決済みに置き換えた写しの列を返す。"""
    _require(isinstance(value, (list, tuple)), f'{name} には列が必要です')
    copied = []
    for record in value:
        _require(type(record) is dict and set(record) == keys,
                 f'{name} の各記録は {sorted(keys)} だけが必要です')
        copied.append(
            {**record, path_key: _resolved(record[path_key], path_key)})
    paths = [record[path_key] for record in copied]
    _require(len(set(paths)) == len(paths),
             f'{name} の {path_key} が同じ実体を指しています')
    return copied


def _file_entity(record):
    path = record['path']
    # FIFO などは読むと戻らないことがあるため、読む前に種類を確かめる。
    _require(path.is_file(), f'状態ファイルが通常ファイルではありません: {path}')
    # 完全状態ファイルは大きくなり得るため、一括では読まず、同じ読み取りの
    # 流れから指紋とバイト数の両方を出す。
    digest, size = hashlib.sha256(), 0
    try:
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
                size += len(chunk)
    except OSError as error:
        raise ValueError(f'状態ファイルを読めません: {path}') from error
    return {'file_id': record['file_id'], 'shard_id': record['shard_id'],
            'sha256': digest.hexdigest(), 'size_bytes': size}


def _observation(attempt):
    where = (f"attempt_id={attempt['attempt_id']!r} "
             f"output_dir={attempt['output_dir']}")
    try:
        record = detached_run.status(attempt['output_dir'])
    except (OSError, ValueError, TypeError, AttributeError) as error:
        # TypeError と AttributeError は記録が JSON の辞書でない場合。
        raise ValueError(f'デタッチ実行の記録を読めません: {where}') from error
    _require(record is not None, f'デタッチ実行の記録がありません: {where}')
    return {'attempt_id': attempt['attempt_id'],
            'shard_id': attempt['shard_id'],
            'outcome': attempt['outcome'],
            **{key: record.get(key) for key in _RECORD_FIELDS}}


def detached_resource_observation(*, concurrency, render_backend,
                                  expected_shard_ids, resource_samples,
                                  attempts, state_files):
    """実行記録と状態ファイルを一度ずつ読み、生観測の辞書を返す。

    ``attempts`` は試行順で、各記録は attempt_id, shard_id, outcome,
    resumed_from_attempt_id, render_seconds, output_dir だけを持つ。
    ``state_files`` の各記録は file_id, shard_id, path だけを持つ。
    他の引数と、ID・shard・outcome などの値の検証は
    resource_observation_report のもので、記録とファイルを読んだ後になる。

    パスはシンボリックリンクを辿り、解決先を読む。解決後に同じになる
    output_dir 同士、path 同士は、読む前に拒否する（ハードリンクは
    検出しない）。detached_run は出力先ごとに直近の記録を一つしか持たず、
    複数の試行が同じ output_dir を指すと同じ記録を重ねて数えるため、
    過去の試行であっても共有は認めない。

    構造の不正、記録が無いか読めないこと、状態ファイルが無い・通常
    ファイルでない・読めないことは、どれも入力が観測に使えないという
    同じ扱いで ValueError とし、部分結果は返さない。

    ``detached`` は試行順の生観測で、記録に無い欄は None。
    ``state_file_entities`` は入力順の指紋とバイト数。
    """
    attempts = _copied(attempts, 'attempts', _ATTEMPT_KEYS, 'output_dir')
    files = _copied(state_files, 'state_files', _STATE_FILE_KEYS, 'path')
    # 副作用のないファイル読み取りを、ロックに触れる status より先に行う。
    entities = [_file_entity(record) for record in files]
    observations = [_observation(attempt) for attempt in attempts]
    shard_attempts = []
    for attempt, observation in zip(attempts, observations):
        row = {key: value for key, value in attempt.items()
               if key != 'output_dir'}
        row['detached_state'] = observation['observed']
        shard_attempts.append(row)
    resources = resource_observation_report(
        concurrency=concurrency, render_backend=render_backend,
        expected_shard_ids=expected_shard_ids,
        resource_samples=resource_samples, shard_attempts=shard_attempts,
        state_files=[{'file_id': e['file_id'], 'shard_id': e['shard_id'],
                      'bytes': e['size_bytes']} for e in entities])
    return {'schema_version': SCHEMA_VERSION, 'resources': resources,
            'detached': observations, 'state_file_entities': entities}
