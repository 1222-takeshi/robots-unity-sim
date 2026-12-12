"""破棄台帳の実体から指紋と task_id 列を導き、受入証拠索引へ渡す(合成専用)。

台帳ファイルを一度だけ読み、同じバイト列から指紋の照合と解析を行う。
索引の入力検証と集計は acceptance_evidence_index に任せる。

限界:

- 指紋の一致は台帳の真正性を示さない。専用タスクの生成、混入がないこと、
  除外マニフェストへの収録は証明しない。
- 合成した fake 台帳だけを想定する。実データへの配線や TA11/A1 の受入を
  意味しない。欠落がゼロでも、受入の合格、A1 の完了、登録可能を意味しない。
- 読み取り後の台帳の変更は検知しない。
- 索引の保存先・保存期間・保存形式、origin/purpose の正式な語彙、
  期待成果物の具体的な集合・試料数・許容差は未固定。
- 個別の受入内容は、既存の索引と同じく検証しない。
"""

import hashlib
from pathlib import Path

from .acceptance_evidence_index import (_require_sha256,
                                        build_acceptance_evidence_index)
from .discarded_tasks import FINAL_STATUSES, _parse
from .exclusion_manifest import _coordinate_key, _require


def _duplicate_positions(tasks):
    """2 件以上の task がある位置を、台帳での初出順に返す。"""
    groups = {}
    for task in tasks:
        key = _coordinate_key(task['block_pos'], 'block_pos')
        # -0.0 は 0.0 にそろえる。
        key = tuple(v + 0.0 for v in key)
        groups.setdefault(key, []).append(task['task_id'])
    return [{'position_key': list(key), 'task_ids': task_ids}
            for key, task_ids in groups.items() if len(task_ids) > 1]


def build_evidence_index_from_discarded_ledger(
    entries,
    *,
    expected_artifacts,
    provenance_keys,
    discarded_ledger_path,
    expected_discarded_ledger_sha256,
):
    """破棄台帳の観測と、それを使って作った受入証拠索引を返す。

    指紋の形式不正、台帳の読み取り失敗、指紋の不一致、台帳や索引入力の
    不正は ValueError。同じ位置の重複は列挙するだけで、合否は判定しない。
    限界はモジュールの説明を参照。
    """
    _require_sha256(expected_discarded_ledger_sha256,
                    'expected_discarded_ledger_sha256')
    # 照合した内容と解析する内容がずれないよう、読み取りは 1 回にする。
    try:
        content = Path(discarded_ledger_path).expanduser().read_bytes()
    except (OSError, RuntimeError, TypeError, ValueError) as error:
        raise ValueError(f'破棄台帳を読み取れません: {error}') from error
    sha256 = hashlib.sha256(content).hexdigest()
    _require(sha256 == expected_discarded_ledger_sha256,
             f'破棄台帳の指紋が一致しません: {sha256}')
    # 深い入れ子の JSON は RecursionError になるので、あわせて変換する。
    try:
        tasks = [*_parse(content).values()]
    except (RecursionError, ValueError) as error:
        raise ValueError(f'破棄台帳が不正です: {error}') from error
    statuses = [task['status'] for task in tasks]

    evidence_index = build_acceptance_evidence_index(
        entries,
        expected_artifacts=expected_artifacts,
        provenance_keys=provenance_keys,
        discarded_ledger_sha256=sha256,
        discarded_task_ids=[task['task_id'] for task in tasks],
    )

    return {
        'schema_version': 1,
        'discarded_ledger': {
            'sha256': sha256,
            'task_count': len(tasks),
            'tasks': [
                {
                    'task_id': task['task_id'],
                    'block_pos': list(task['block_pos']),
                    'origin': task['origin'],
                    'purpose': task['purpose'],
                    'status': task['status'],
                }
                for task in tasks
            ],
            'status_counts': {
                status: statuses.count(status)
                for status in ('recorded', *FINAL_STATUSES)
            },
            'duplicate_positions': _duplicate_positions(tasks),
        },
        'evidence_index': evidence_index,
    }
