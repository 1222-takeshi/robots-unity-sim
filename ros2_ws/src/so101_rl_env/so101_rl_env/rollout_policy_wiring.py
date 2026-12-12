"""評価経路の方策コアを、全状態を受け取る記録用ロールアウトにつなぐ。"""

from copy import deepcopy as _deepcopy

from .recovery_snapshot import _count, _jsonable, _require, _validated_state
from . import rollout_policy_core as _core

__all__ = ['build_policy_action']


def build_policy_action(*, input_features, task, default_template_id, language,
                        action_mode, infer):
    """文脈の写しと、ゲート適用前の増分行動を返す callable を返す。

    指示文とカメラの選択は構築時に確定する。前処理・後処理・種付け・
    次元整理と実モデルの扱いは、注入する ``infer(step, batch)`` の
    責務とする。呼び出し順や再試行は呼び出し側が管理する。

    ``infer`` は ``action_mode`` の表現で、関節数と同数の有限な数値を
    list・tuple・1次元の NumPy 配列のいずれかで返す。torch テンソルや
    バッチ次元付きの値は受け付けない。注入側であらかじめ
    ``squeeze(0).cpu().numpy()`` 相当の変換を済ませる。
    戻り値の検査は推論後に行うため、検査に失敗しても ``infer`` の
    内部状態（行動チャンクや乱数）は巻き戻らない。

    callable は1タスク専用で、タスクごとに作り直す。環境や記録の
    ``task_id`` / ``task_fingerprint`` との一致は検証しない。
    ゲート規則・乱数の種・画像の採番や形式・試料数・許容値は固定せず、
    合否は判定しない。

    各呼び出しでは完全状態のステップを照合し、絶対角の変換にはその
    状態の関節角を使う。``rendered`` の実体や形状、および完全状態と
    同じフレームに由来するかは、この配線では検証できない。
    """
    _require(isinstance(action_mode, str) and action_mode in _core._ACTION_MODES,
             f'action_mode は {_core._ACTION_MODES} のいずれかが必要です')
    _require(callable(infer), 'infer は呼び出し可能である必要があります')
    context = _core.prepare_policy_context(
        input_features=input_features, task=task,
        default_template_id=default_template_id, language=language)

    def policy_action(step, rendered, state):
        _count(step, 'step')
        state = _validated_state(_jsonable(state))
        _require(state['steps'] == step, 'state の steps が step と不一致です')
        batch = _core.observation_batch(context, rendered)
        action = infer(step, batch)
        return _core.delta_action(action=action, joints=state['q'],
                                  action_mode=action_mode)

    return _deepcopy(context), policy_action
