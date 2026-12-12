"""台帳ファイルの明示した記録と型式定義の実体を照合する。

``definition_provenance`` は渡された辞書の整合だけを見る。ここはその
前段と後段を足す。呼び出し側が明示した台帳ファイルを、期待指紋と
厳密 JSON（入れ子含む重複キー・非有限値を拒否）で読み、明示した
集合・記録だけを取り出して同検証へ渡し、続いて既存の型式定義解決
部品（compat CLI 経由の索引解決と正規化ハッシュ再計算）で定義実体が
来歴と一致するか確かめる。複製は明示指定のみで探索せず、現在の
コミットが来歴の複製コミットと一致し、定義関連ファイルに未コミット
差分がないことを既存検査で求める。

具体値に既定値は置かない。台帳のパス・指紋・版・集合名・記録名・
内容ハッシュ欄、期待する来歴、複製の場所はすべて呼び出し側の明示
とする。台帳内の明示していない記録は検査しない（旧記録の移行や
全記録必須化の判断をここで固定しないため）。台帳への書き込みと
登録経路への配線は含まない。

限界: 来歴の ``repository`` 文字列と複製の接続先の同一性は確かめ
ない。索引のハッシュ欄自体は既存解決部品が照合しないため未照合で、
確かめるのは定義実体の再計算ハッシュと来歴の一致である。compat CLI
は互換先の定義も先に解決するため、それを持たない複製では明示した
定義があっても失敗する。内容ハッシュの実体（タスクファイルや
データセット）との照合は既存の台帳検証の責任で、ここには含まない。
複製の確認と CLI 実行の間に複製が書き換わる競合は防がない。既存の
未コミット差分検査は無視設定の未追跡ファイルを見ないため、定義が
そのコミットに含まれることまでは保証しない（再計算ハッシュが来歴と
一致することは保証する）。
"""

import hashlib
import os
from pathlib import Path
import re

from .definition_provenance import _text, check_ledger_definition_provenance
from .exclusion_manifest import _require, _strict_json_loads
from .object_definition_client import (
    COMPAT_CLI_REL_PATH, IDENTITY_KEYS, INDEX_REL_PATH,
    ObjectDefinitionError, _read_repo_commit, _validate_tasks_via_cli)

SCHEMA_VERSION = 1
_SOURCE_KEYS = {'path', 'expected_sha256', 'schema_version',
                'collection_key', 'record_id', 'content_hash_key'}
_HEX64 = re.compile(r'[0-9a-fA-F]{64}')


def _expanded(value, label):
    try:
        return Path(value).expanduser()
    except RuntimeError as error:
        raise ValueError(f'{label}: パスを展開できません: {error}') from error


def _read_record(label, source):
    """台帳 1 件を指紋つきで厳密に読み、(記録, ファイル情報) を返す。"""
    _require(isinstance(source, dict) and set(source) == _SOURCE_KEYS,
             f'{label}: 指定のキーに過不足があります')
    _require(isinstance(source['path'], (str, os.PathLike))
             and str(source['path']),
             f'{label}: path が不正です')
    _require(isinstance(source['expected_sha256'], str)
             and _HEX64.fullmatch(source['expected_sha256']),
             f'{label}: expected_sha256 は全 64 桁の 16 進が必要です')
    _require(type(source['schema_version']) is int,
             f'{label}: schema_version は整数が必要です')
    for key in ('collection_key', 'record_id', 'content_hash_key'):
        _require(_text(source[key]),
                 f'{label}: {key} は空でない文字列が必要です')
    path = _expanded(source['path'], label)
    # 照合した内容と解析する内容がずれないよう、読み取りは 1 回にする。
    try:
        content = path.read_bytes()
    except OSError as error:
        raise ValueError(f'{label}: 台帳を読み取れません: {error}') from error
    actual = hashlib.sha256(content).hexdigest()
    _require(actual == source['expected_sha256'].lower(),
             f'{label}: 台帳の指紋が一致しません: {actual}')
    try:
        ledger = _strict_json_loads(content)
    except ValueError as error:
        raise ValueError(f'{label}: 台帳 JSON が不正です: {error}') from error
    _require(isinstance(ledger, dict), f'{label}: 台帳は辞書が必要です')
    _require(type(ledger.get('schema_version')) is int
             and ledger['schema_version'] == source['schema_version'],
             f'{label}: 台帳の schema_version が指定と一致しません')
    collection = ledger.get(source['collection_key'])
    _require(isinstance(collection, dict),
             f"{label}: 集合 {source['collection_key']!r} が辞書ではありません")
    _require(source['record_id'] in collection,
             f"{label}: 記録 {source['record_id']!r} がありません")
    record = collection[source['record_id']]
    _require(isinstance(record, dict), f'{label}: 記録は辞書が必要です')
    return record, {'ledger_path': str(path), 'ledger_sha256': actual,
                    'ledger_schema_version': source['schema_version'],
                    'collection_key': source['collection_key'],
                    'record_id': source['record_id']}


def _check_definition_entity(definition, commit, repo_root):
    """明示した複製で定義実体を解決し、再計算ハッシュまで照合する。"""
    _require(isinstance(repo_root, (str, os.PathLike)) and str(repo_root),
             'definition_repo_root が不正です')
    try:
        root = _expanded(repo_root, 'definition_repo_root').resolve()
    except OSError as error:
        raise ValueError(
            f'definition_repo_root を解決できません: {error}') from error
    _require(root.is_dir() and (root / '.git').exists()
             and (root / INDEX_REL_PATH).is_file()
             and (root / COMPAT_CLI_REL_PATH).is_file(),
             f'定義複製の構成がそろっていません: {root}')
    # 既存解決部品が読む索引は複製内のこの 1 つだけなので、来歴が
    # 別の索引を指す場合は黙って読み替えず拒否する。
    _require(definition['index_path'] == INDEX_REL_PATH.as_posix(),
             'index_path が解決部品の読む索引と一致しません')
    try:
        head = _read_repo_commit(root, 'ledger_definition_check')
        _require(head.lower() == commit.lower(),
                 f'複製の現在のコミットが来歴と一致しません: {head}')
        # 型式と版と期待ハッシュの 1 行を既存 CLI へ渡すと、索引から
        # 定義実体を解決し、正規化ハッシュの再計算と照合まで行う。
        _validate_tasks_via_cli(root, [{key: definition[key] for key in
                                        (*IDENTITY_KEYS,
                                         'normalized_text_sha256')}],
                                'ledger_definition_check')
    except ObjectDefinitionError as error:
        raise ValueError(f'定義実体の解決に失敗しました: {error}') from error


def check_ledger_definition_files(sources, *, expected_provenance,
                                  definition_repo_root):
    """明示した台帳記録の来歴と定義実体を照合し、要約を返す。

    ``sources`` は記録名から指定（``path``・``expected_sha256``・
    ``schema_version``・``collection_key``・``record_id``・
    ``content_hash_key``、過不足なし）への対応で、空と、同じ記録の
    二重指定は拒否する。来歴の欄・型・期待との一致と別欄の内容
    ハッシュは ``check_ledger_definition_provenance`` が検査する。
    不正・不一致はすべて ValueError で、ファイルは変更しない。
    """
    _require(isinstance(sources, dict) and sources
             and all(_text(label) for label in sources),
             'sources は空でない記録名から指定への対応が必要です')
    records, files, selected = {}, {}, set()
    for label in sorted(sources):
        records[label], files[label] = _read_record(label, sources[label])
        try:
            resolved = str(Path(files[label]['ledger_path']).resolve())
        except OSError as error:
            raise ValueError(
                f'{label}: 台帳パスを解決できません: {error}') from error
        selection = (resolved,
                     files[label]['collection_key'],
                     files[label]['record_id'])
        _require(selection not in selected,
                 f'{label}: 同じ台帳記録が二重に指定されています')
        selected.add(selection)
    report = check_ledger_definition_provenance(
        records, expected_provenance=expected_provenance,
        content_hash_keys={label: sources[label]['content_hash_key']
                           for label in sources})
    _check_definition_entity(report['object_definition'],
                             report['object_definition_repo_commit'],
                             definition_repo_root)
    return {'schema_version': SCHEMA_VERSION,
            'object_definition': report['object_definition'],
            'object_definition_repo_commit':
                report['object_definition_repo_commit'],
            'records': {label: {**report['records'][label], **files[label]}
                        for label in sorted(sources)}}
