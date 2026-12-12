"""タスクのロールアウト実行と、その結果の保存をつなぐ。"""

import os
from pathlib import Path

from .recovery_snapshot import _require
from .rollout_image_store import _fold
from .rollout_wiring import save_recorded_rollout
from .task_rollout_wiring import run_task_rollout

__all__ = ['run_and_save_task_rollout']


def _require_destinations(record_path, image_directory):
    """保存先が未使用で重ならず、親が既存ディレクトリであることを確かめる。"""
    record_path, image_directory = Path(record_path), Path(image_directory)
    _require(not os.path.lexists(record_path)
             and not os.path.lexists(image_directory),
             '記録と画像の保存先はどちらも新規である必要があります')
    # 同一や画像先が記録先の内側なら実行後の保存が必ず失敗し、
    # 記録先が画像先の内側なら余分なファイルとなり画像を読み戻せない。
    # 大文字小文字や正規化を区別しないファイルシステムに備えて畳んで比べる。
    record, images = ([_fold(part) for part in path.resolve().parts]
                      for path in (record_path, image_directory))
    common = min(len(record), len(images))
    _require(record[:common] != images[:common],
             '記録と画像の保存先は同一や入れ子にできません')
    _require(record_path.parent.is_dir() and image_directory.parent.is_dir(),
             '保存先の親は既存のディレクトリである必要があります')


def run_and_save_task_rollout(*, record_path, image_directory, task, task_id,
                              object_provenance, input_features,
                              default_template_id, language, action_mode, infer,
                              provenance, gate_profile, max_steps,
                              capture_post_action_image, environment, render,
                              apply_gate, image_reference, judge):
    """タスクを一度実行し、その実行の記録と画像を指定先へ保存する。

    戻り値は (方策文脈, 検証済み記録)。画像は返さない。保存先が既に
    ある（壊れたリンクを含む）、二つが同一や入れ子、親が既存の
    ディレクトリでない場合は、環境・推論・描画に触れる前に拒否する。
    同一や入れ子は NFC と casefold で保守的に比べるため、区別する
    ファイルシステムでは別の場所も拒否しうる。書き込み権限は検査しない。

    事前検査は保存先を予約しない。保存の直前に新規かを再確認するが、
    その後に他者が作ったものは保護せず、保存失敗時の片付けで削除
    される場合がある。二つのパスの公開は原子的ではない。実行や保存に
    失敗しても環境は巻き戻さず、再試行もしない。

    入力や画像の真正性は検証しない。ゲート、シード、画像の採番と形式、
    サンプル数、再試行などの正式な値や保存配置は定めず、合否も判定しない。
    """
    _require_destinations(record_path, image_directory)
    context, record, images = run_task_rollout(
        task=task, task_id=task_id, object_provenance=object_provenance,
        input_features=input_features,
        default_template_id=default_template_id, language=language,
        action_mode=action_mode, infer=infer, provenance=provenance,
        gate_profile=gate_profile, max_steps=max_steps,
        capture_post_action_image=capture_post_action_image,
        environment=environment, render=render, apply_gate=apply_gate,
        image_reference=image_reference, judge=judge)
    save_recorded_rollout(record_path, image_directory, record, images)
    return context, record
