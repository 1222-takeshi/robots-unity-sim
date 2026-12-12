"""台帳記録の型式定義来歴がそろい、期待した定義と一致するか確かめる。

設計（VLA-6 道具立て §3.2）は、タスクとデータの両台帳で型式 ID・
スキーマ版・定義版・正規化 SHA-256 全桁・定義保存先を必須化し、
固定コミットの定義と突合すること、タスク／データ内容ハッシュを
定義ハッシュと別欄に置くことを求める。一方、固定コミットと型式の
具体値は正式事前登録で固定する事項なので、ここには既定値を置かず、
期待する来歴は呼び出し側の明示とする。

欄の形は既存経路にそろえる。``object_definition`` の 6 欄は
compat CLI の来歴記録、``object_definition_repo_commit`` は対象定義
クライアントが付ける複製コミットで、型や桁数の検査もそちらの基準に
合わせる。内容ハッシュの欄名は台帳ごとに違う（タスク台帳とデータ
台帳で異なる）ため、記録ごとに呼び出し側が明示する。

検証するのは渡された辞書の整合だけである。台帳ファイルの読み書き、
定義実体の解決やハッシュの再計算、既存 CLI への配線は含まない。
欠落した記録を旧形式として通す経路は置かず、明示的に拒否する。
"""

from copy import deepcopy
import re

SCHEMA_VERSION = 1
_DEFINITION_KEYS = {'type_id', 'schema_version', 'definition_version',
                    'normalized_text_sha256', 'repository', 'index_path'}
_PROVENANCE_KEYS = {'object_definition', 'object_definition_repo_commit'}
_HEX64 = re.compile(r'[0-9a-fA-F]{64}')
_COMMIT = re.compile(r'[0-9a-fA-F]{40,64}')


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _text(value):
    # 前後空白・改行・制御文字を含む識別子やパスは、読み込み時の
    # 残りや空白違いの重複を見逃さないよう拒否する。
    return (isinstance(value, str) and bool(value)
            and value == value.strip()
            and all(ch.isprintable() for ch in value))


def _provenance(value, label):
    """来歴 1 件の欄と型を検査し、写しを返す。"""
    _require(isinstance(value, dict) and set(value) == _PROVENANCE_KEYS,
             f'{label}: 来歴のキーに過不足があります')
    definition = value['object_definition']
    _require(isinstance(definition, dict)
             and set(definition) == _DEFINITION_KEYS,
             f'{label}: object_definition のキーに過不足があります')
    for key in ('type_id', 'repository', 'index_path'):
        _require(_text(definition[key]),
                 f'{label}: {key} は空でない文字列が必要です')
    _require(type(definition['schema_version']) is int,
             f'{label}: schema_version は整数が必要です')
    version = definition['definition_version']
    _require(type(version) is int or _text(version),
             f'{label}: definition_version は整数か空でない文字列が必要です')
    _require(isinstance(definition['normalized_text_sha256'], str)
             and _HEX64.fullmatch(definition['normalized_text_sha256']),
             f'{label}: normalized_text_sha256 は全 64 桁の 16 進が必要です')
    commit = value['object_definition_repo_commit']
    _require(isinstance(commit, str) and _COMMIT.fullmatch(commit),
             f'{label}: object_definition_repo_commit が不正です')
    return deepcopy(value)


def _same_provenance(actual, expected, label):
    """16 進の欄は大文字小文字を問わず、他は型まで含めて一致を求める。"""
    for key, wanted in expected['object_definition'].items():
        got = actual['object_definition'][key]
        same = (got.lower() == wanted.lower()
                if key == 'normalized_text_sha256'
                else type(got) is type(wanted) and got == wanted)
        _require(same, f'{label}: {key} が期待した定義と一致しません')
    _require(actual['object_definition_repo_commit'].lower()
             == expected['object_definition_repo_commit'].lower(),
             f'{label}: object_definition_repo_commit が期待と一致しません')


def check_ledger_definition_provenance(records, *, expected_provenance,
                                       content_hash_keys):
    """全記録が期待した型式定義来歴と別欄の内容ハッシュを持つか確かめる。

    records は記録名から台帳記録（辞書）への対応で、空は拒否する
    （何も確かめずに通さない）。content_hash_keys は同じ記録名ごとに
    内容ハッシュの欄名を明示する対応で、定義来歴の欄名は指定できない。
    記録の他の欄は台帳ごとに違うため検査しない。内容ハッシュは
    全 64 桁の 16 進であることだけを確かめ、実体との照合は呼び出し側と
    既存の台帳検証の責任とする。定義ハッシュとの値の比較もしない
    （別欄であることが要件で、値の関係に規則は置かない）。

    返すのは本報告の schema_version（定義のスキーマ版とは別物）、
    期待した来歴の写し、記録名順の内容ハッシュ一覧だけの辞書で、
    16 進の欄はすべて小文字へそろえる。ファイル入出力は含まない。
    """
    expected = _provenance(expected_provenance, 'expected_provenance')
    _require(isinstance(records, dict) and records
             and all(_text(name) for name in records),
             'records は空でない記録名から記録への対応が必要です')
    _require(isinstance(content_hash_keys, dict)
             and set(content_hash_keys) == set(records),
             'content_hash_keys は records と同じ記録名が必要です')
    checked = {}
    for name in sorted(records):
        record = records[name]
        _require(isinstance(record, dict), f'{name}: 記録は辞書が必要です')
        missing = sorted(_PROVENANCE_KEYS - set(record))
        _require(not missing, f'{name}: 定義来歴が欠けています: {missing}')
        _same_provenance(
            _provenance({k: record[k] for k in _PROVENANCE_KEYS}, name),
            expected, name)
        key = content_hash_keys[name]
        _require(_text(key) and key not in _PROVENANCE_KEYS
                 and key != 'normalized_text_sha256',
                 f'{name}: 内容ハッシュは定義来歴と別欄が必要です')
        digest = record.get(key)
        _require(isinstance(digest, str) and _HEX64.fullmatch(digest),
                 f'{name}: {key} は全 64 桁の 16 進が必要です')
        checked[name] = {'content_hash_key': key,
                         'content_sha256': digest.lower()}
    expected['object_definition']['normalized_text_sha256'] = (
        expected['object_definition']['normalized_text_sha256'].lower())
    expected['object_definition_repo_commit'] = (
        expected['object_definition_repo_commit'].lower())
    return {'schema_version': SCHEMA_VERSION, **expected,
            'records': checked}
