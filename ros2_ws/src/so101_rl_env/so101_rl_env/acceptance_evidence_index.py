"""技術受入確認の観測報告と破棄タスクの対応を束ねる索引(合成専用)。

メモリ内の値だけを扱い、レビュー用の生の観測を返す。ファイル I/O や
実データへのアダプタは持たない。

限界:

- 入力はすべて申告値で、指紋の一致は真正性を示さない。
- 破棄台帳の指紋と台帳の実体との対応は検証しない。
- 個別の受入項目の内容、母数、試料、許容差、式、教師、状態画像は
  検証しない。
- 専用タスクが生成されたことや、混入がないことは証明しない。
- 来歴値の一致は、同じ条件で得たことの証明ではない。
- 索引の保存先、保存期間、保存形式は未決定。
- 欠落がゼロでも、受入の合格、A1 の完了、登録可能を意味しない。
"""

import hashlib
import math
import re

from .run_manifest import canonical_json_bytes

_EXPECTED_FIELDS = ('item_id', 'artifact_id')
_ENTRY_FIELDS = (
    'item_id', 'artifact_id', 'report', 'declared_sha256', 'provenance',
    'task_ids',
)


def _require_sequence(value, name):
    if not isinstance(value, (list, tuple)):
        raise ValueError(f'{name} は list か tuple が必要')
    return value


def _require_row(value, fields, name):
    if not isinstance(value, dict) or set(value) != set(fields):
        raise ValueError(f'{name} はキー {fields} だけを持つ dict が必要')
    return value


def _require_text(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{name} は空白だけではない文字列が必要')
    return value


def _require_unique_texts(value, name):
    texts = [_require_text(v, name) for v in _require_sequence(value, name)]
    if len(set(texts)) != len(texts):
        raise ValueError(f'{name} に重複がある')
    return texts


def _require_sha256(value, name):
    if not isinstance(value, str) or not re.fullmatch('[0-9a-f]{64}', value):
        raise ValueError(f'{name} は 64 桁の小文字 16 進が必要')
    return value


def _require_key(row, seen, name):
    key = tuple(_require_text(row[f], f) for f in _EXPECTED_FIELDS)
    if key in seen:
        raise ValueError(f'{name} の (item_id, artifact_id) が重複: {key}')
    return key


def _check_json(value, ancestors):
    """厳密な JSON 値かを再帰的に確かめる。ancestors は循環の検出用。"""
    if value is None or isinstance(value, (str, bool, int)):
        return
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError('report に非有限の数値がある')
        return
    if not isinstance(value, (dict, list)):
        raise ValueError(f'report に JSON でない型がある: {type(value)}')
    if id(value) in ancestors:
        raise ValueError('report に循環参照がある')
    ancestors.add(id(value))
    if isinstance(value, dict):
        if any(not isinstance(k, str) for k in value):
            raise ValueError('report に文字列でないキーがある')
        children = value.values()
    else:
        children = value
    for child in children:
        _check_json(child, ancestors)
    ancestors.remove(id(value))


def _report_sha256(report):
    if not isinstance(report, dict):
        raise ValueError('report は dict が必要')
    try:
        _check_json(report, set())
        data = canonical_json_bytes(report)
    except RecursionError as error:
        raise ValueError('report の入れ子が深すぎる') from error
    if type(report.get('schema_version', 0)) is not int:
        raise ValueError('report の schema_version は整数が必要')
    return hashlib.sha256(data).hexdigest()


def build_acceptance_evidence_index(
    entries,
    *,
    expected_artifacts,
    provenance_keys,
    discarded_ledger_sha256,
    discarded_task_ids,
):
    """観測報告を期待成果物と破棄タスクに対応づけた dict を返す。

    欠落、期待外、台帳未掲載、未参照、来歴値の差異は例外にせず列挙する。
    入力の構造不正、重複、指紋の不一致は ValueError。入力は変更しない。

    present_artifact_count は期待外を含む実報告の総数であり、期待成果物の
    うち存在するものの数ではない。

    合否は判定しない。値はすべて申告値で真正性はなく、台帳の指紋と実体の
    対応、個別の受入内容(母数、試料、許容差、式、教師、状態画像)は
    検証しない。専用タスクの生成や混入がないことの証明にもならない。
    来歴の一致は同条件の証明ではない。保存先、期間、形式は未決定。
    欠落がゼロでも受入合格、A1 完了、登録可能を意味しない。
    """
    keys = _require_unique_texts(provenance_keys, 'provenance_keys')
    _require_sha256(discarded_ledger_sha256, 'discarded_ledger_sha256')
    discarded = _require_unique_texts(discarded_task_ids, 'discarded_task_ids')
    discarded_set = set(discarded)

    expected = {}  # 順序つき集合として使う
    for row in _require_sequence(expected_artifacts, 'expected_artifacts'):
        _require_row(row, _EXPECTED_FIELDS, 'expected_artifacts の行')
        expected[_require_key(row, expected, 'expected_artifacts')] = None

    present = {}
    for row in _require_sequence(entries, 'entries'):
        _require_row(row, _ENTRY_FIELDS, 'entries の行')
        key = _require_key(row, present, 'entries')
        digest = _report_sha256(row['report'])
        declared = _require_sha256(row['declared_sha256'], 'declared_sha256')
        if declared != digest:
            raise ValueError(f'declared_sha256 が report と不一致: {key}')
        provenance = _require_row(row['provenance'], keys, 'provenance')
        task_ids = _require_unique_texts(row['task_ids'], 'task_ids')
        present[key] = {
            'item_id': key[0],
            'artifact_id': key[1],
            'report_sha256': digest,
            'report_schema_version': row['report'].get('schema_version'),
            'report_keys': sorted(row['report']),
            'provenance': {
                k: _require_text(provenance[k], 'provenance の値')
                for k in keys
            },
            'task_ids': task_ids,
            'unledgered_task_ids': [
                t for t in task_ids if t not in discarded_set
            ],
        }

    missing = [key for key in expected if key not in present]
    orphan = [key for key in present if key not in expected]
    ordered = [present[key] for key in expected if key in present]
    ordered += [present[key] for key in orphan]
    referenced = {t for a in ordered for t in a['task_ids']}

    return {
        'schema_version': 1,
        'expected_artifact_count': len(expected),
        'present_artifact_count': len(present),
        'missing_artifacts': [
            dict(zip(_EXPECTED_FIELDS, key)) for key in missing
        ],
        'orphan_artifacts': [
            dict(zip(_EXPECTED_FIELDS, key)) for key in orphan
        ],
        'artifacts': ordered,
        'discarded_ledger_sha256': discarded_ledger_sha256,
        'discarded_task_count': len(discarded),
        'referenced_discarded_task_ids': [
            t for t in discarded if t in referenced
        ],
        'unreferenced_discarded_task_ids': [
            t for t in discarded if t not in referenced
        ],
        'unledgered_task_ids': sorted(referenced - discarded_set),
        'provenance_values': {
            k: sorted({a['provenance'][k] for a in ordered}) for k in keys
        },
    }
