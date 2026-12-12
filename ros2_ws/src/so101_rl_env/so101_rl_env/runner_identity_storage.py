"""保存済みの回復実演用経路と評価経路を読み戻し、画像実体も比較する。"""

from pathlib import Path

from .exclusion_manifest import _require
from .rollout_image_store import _record_sha256, load_rollout_images
from .rollout_record import load_record
from .rollout_record_set_storage import (
    _PATH_KEYS, _copied_entries, _image_entity, _require_distinct_paths)
from .runner_identity_report import runner_identity_report

SCHEMA_VERSION = 1


def _require_distinct_objects(paths):
    """解決後の名前が異なる同一実体も、種類ごとに拒否する。"""
    _require_distinct_paths(paths)
    for position, key in enumerate(_PATH_KEYS):
        seen = set()
        for pair in paths:
            try:
                info = Path(pair[position]).stat()
            except (FileNotFoundError, NotADirectoryError):
                # 不在時の例外は既存の読み込み側に任せる。
                continue
            identity = (info.st_dev, info.st_ino)
            _require(identity not in seen, f'{key} が重複しています')
            seen.add(identity)


def _load_route(paths):
    records, sources = [], []
    for index, (record_path, image_directory) in enumerate(paths):
        # 解決済みのパスに置き換えると、画像保存先のリンク検査を迂回する。
        record = load_record(record_path)
        source = _image_entity(index, record['task_id'],
                               load_rollout_images(image_directory, record))
        source['record_sha256'] = _record_sha256(record)
        records.append(record)
        sources.append(source)
    return records, sources


def _index_images(records, sources):
    return {record['task_id']: (record['steps'],
                               {image['image_ref']: image for image in source['images']})
            for record, source in zip(records, sources)}


def _compare_images(task, recovery, evaluation):
    left_steps, left_images = recovery
    right_steps, right_images = evaluation
    rows = []
    for compared in task['steps']:
        step = compared['step']
        for kind in ('observation', 'post_action'):
            field = f'{kind}_image_ref'
            left = left_images.get(left_steps[step][field])
            right = right_images.get(right_steps[step][field])
            same = left['sha256'] == right['sha256'] if left and right else None
            rows.append(dict(step=step, kind=kind,
                             recovery=left.copy() if left is not None else None,
                             evaluation=right.copy() if right is not None else None,
                             same_bytes=same))
    same_count = sum(row['same_bytes'] is True for row in rows)
    different_count = sum(row['same_bytes'] is False for row in rows)
    return dict(
        task_id=task['task_id'], images=rows, compared_step_count=len(task['steps']),
        compared_image_count=same_count + different_count,
        same_bytes_count=same_count, different_bytes_count=different_count,
        recovery_only_count=sum(row['recovery'] is not None and row['evaluation'] is None
                                for row in rows),
        evaluation_only_count=sum(row['recovery'] is None and row['evaluation'] is not None
                                  for row in rows),
        both_absent_count=sum(row['recovery'] is None and row['evaluation'] is None
                              for row in rows))


def report_stored_runner_identity(recovery_entries, evaluation_entries, *,
                                  expected_task_ids, provenance_condition_keys):
    """保存した記録と画像の生観測を返す。試料と来歴の比較キーは明示する。

    各経路には record_path と image_directory だけを持つ辞書の列を渡す。
    経路内・経路間の同種の保存先は読み込み前の検査時点で重複を拒否する。破損や
    不一致では既存の読み込み例外を送出し、部分結果は返さない。

    保存実体が別でも独立した実行や真正性は証明できず、同じ内容の別コピーは
    指紋の一致としてのみ観測される。画像バイト列が記録状態を描画したもの
    であることは証明しない。2 経路のファイルの読み込みはアトミックではなく、
    重複検査から読み込みまでのパスの差し替えなど、並行変更で観測は食い違い得る。
    各画像集合は読み込んだ記録と照合する。
    画像は共通ステップの種別ごとに SHA-256 でバイト列の同一性を比較し、
    画素や意味の比較は行わない。合成データでの確認は TA1 の実受入を意味しない。
    """
    recovery_paths = _copied_entries(recovery_entries)
    evaluation_paths = _copied_entries(evaluation_entries)
    _require_distinct_objects(recovery_paths + evaluation_paths)
    recovery_records, recovery_sources = _load_route(recovery_paths)
    evaluation_records, evaluation_sources = _load_route(evaluation_paths)
    report = runner_identity_report(
        recovery_records, evaluation_records, expected_task_ids=expected_task_ids,
        provenance_condition_keys=provenance_condition_keys)
    recovery = _index_images(recovery_records, recovery_sources)
    evaluation = _index_images(evaluation_records, evaluation_sources)
    return dict(
        schema_version=SCHEMA_VERSION, runner_identity=report,
        sources=dict(recovery=recovery_sources, evaluation=evaluation_sources),
        image_comparisons=[_compare_images(task, recovery[task['task_id']],
                                           evaluation[task['task_id']])
                           for task in report['tasks']])
