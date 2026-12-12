"""保存済みロールアウト記録の生観測から受入証拠索引の entry を作る(合成専用)。"""

from .acceptance_evidence_index import _report_sha256, _require_text
from .rollout_record_set_storage import report_stored_rollout_record_set


def stored_rollout_record_set_evidence_entry(
    record_entries,
    *,
    expected_task_ids,
    item_id,
    artifact_id,
    provenance,
):
    """保存済み記録と画像を一度報告し、同じ報告から指紋と task_ids を導く。

    task_ids は観測された ID の初出順の写し。欠落した期待 ID は含めず、
    期待外の ID は含める。同じ ID の別記録は列では 1 件にまとまり、
    重複は report に生観測として残る。空の record_entries も許容する。
    読み戻しや検証の例外はそのまま送出し、部分結果は返さない。

    provenance は索引と同じく dict を受け付け、読み戻し前に基底 dict の
    items から浅く写す。元の辞書への後続の更新と、サブクラスによる辞書の
    読み出しメソッドの上書きが写しに影響することを避けるためである。
    来歴キーの集合と値の検証は索引に任せる。

    item_id、artifact_id、provenance は呼び出し側の申告であり、指紋の
    整合は真正性を示さない。バイト列が対象状態の描画かは未検証で、
    記録と画像の読み取りは非アトミック。返却後の entry は可変で、索引は
    task_ids を report から再導出しないため、その書き換えは検出されない。
    合否、A1 完了、登録可否は判定せず、閾値・許容値も返さない。
    画像採番・形式・保存配置、試料数、期待成果物集合、来歴キー、
    索引の保存先・期間・形式は固定しない。
    """
    item_id = _require_text(item_id, 'item_id')
    artifact_id = _require_text(artifact_id, 'artifact_id')
    if not isinstance(provenance, dict):
        raise ValueError('provenance は dict が必要')
    provenance = {key: value for key, value in dict.items(provenance)}

    report = report_stored_rollout_record_set(
        record_entries, expected_task_ids=expected_task_ids)
    return {
        'item_id': item_id,
        'artifact_id': artifact_id,
        'report': report,
        'declared_sha256': _report_sha256(report),
        'provenance': provenance,
        'task_ids': list(report['record_set']['task_ids']['observed_task_ids']),
    }
