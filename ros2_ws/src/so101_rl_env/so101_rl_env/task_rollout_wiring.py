"""同じタスクから記録用の識別情報と方策を組み立てる。"""

from copy import deepcopy

from .recovery_snapshot import _identity, _jsonable, _require
from .rollout_policy_wiring import build_policy_action
from .rollout_wiring import run_recorded_rollout

__all__ = ['run_task_rollout']


def run_task_rollout(*, task, task_id, object_provenance, input_features,
                     default_template_id, language, action_mode, infer,
                     provenance, gate_profile, max_steps,
                     capture_post_action_image, environment, render, apply_gate,
                     image_reference, judge):
    """同じタスクの写しから方策文脈と識別情報を確定して実行する。

    戻り値は (方策文脈, 検証済み記録, 画像参照からバイト列への辞書)。
    入力の検査、識別情報と方策文脈の構築は環境に触れる前に済ませる。
    task_id は呼び出し側が命名し、タスク内容からは導出しない。

    環境の色・置き場・初期状態がタスクに対応することはアダプタの
    規約とする。描画結果の実体や同一フレーム由来であること、
    provenance・gate_profile・object_provenance の内容の真正性は
    検証しない。

    指紋は language・default_template_id・action_mode を含まず、
    記録には指示文などの専用欄がない。infer が指示文を使うことや、
    infer の内部状態が初期化されていることも検証しない。
    """
    _require(isinstance(task, dict), 'task が辞書でない')
    _require(isinstance(task_id, str) and task_id.strip(), 'task_id が空白か文字列でない')
    _require(isinstance(provenance, dict), 'provenance が辞書でない')
    provenance_snapshot = _jsonable(provenance)
    # 参照される欄だけ深く写し、NumPy の値を型変換せずに保持する。
    # 他の欄にコピーできない付加情報があっても受け付ける。
    task_snapshot = task.copy()
    for key in ('color', 'zone_color', 'block_pos', 'template_id', '_resolved_object'):
        if key in task_snapshot:
            task_snapshot[key] = deepcopy(task_snapshot[key])

    identity = _identity(task_snapshot, task_id, object_provenance)
    context, policy_action = build_policy_action(
        task=task_snapshot, input_features=input_features,
        default_template_id=default_template_id, language=language,
        action_mode=action_mode, infer=infer)
    record, images = run_recorded_rollout(
        **identity, provenance=provenance_snapshot, gate_profile=gate_profile,
        max_steps=max_steps, capture_post_action_image=capture_post_action_image,
        environment=environment, render=render, policy_action=policy_action,
        apply_gate=apply_gate, image_reference=image_reference, judge=judge)
    return context, record, images
