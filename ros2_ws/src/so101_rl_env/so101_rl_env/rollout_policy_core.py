"""回復実演用経路が評価経路の観測・指示・行動変換をそのまま使う層。

``eval_vla`` のカメラ選択・実効テンプレート・指示文・観測バッチと
``act_common.delta_from_absolute`` を再実装せず、同じ関数を呼ぶ。
評価経路自体は変更しないため、正式照合が指紋を取るコード集合にも
触れない。方策の読み込み・描画・推論・種付け・ゲートはここに置かず、
実アダプタと、明示プロファイルを受ける注入配線の残件とする。

言語・既定テンプレート・行動様式に暗黙の既定値はなく、呼び出し側が
明示する。未確定の実行条件・ゲート規則・合否や許容値は固定しない。
描画結果は ``rollout_wiring`` が方策へ渡す不透明な値のままで、ここでは
評価経路と同じ「画像と関節状態の組」で、どちらも欠けていない
ことだけを検査し、画像や状態の実体・形状・真正性は検証しない。
"""

from . import eval_vla
from .env import JOINT_NAMES
from .recovery_snapshot import _jsonable, _require, _vector

_CONTEXT_KEYS = {'camera_keys', 'template_id', 'language', 'instruction'}
_ACTION_MODES = ('absolute', 'delta')


def _text(value, name):
    _require(isinstance(value, str) and bool(value.strip()),
             f'{name} には空白だけではない文字列が必要です')
    return value


def prepare_policy_context(*, input_features, task, default_template_id,
                           language):
    """1タスク分のカメラ・実効テンプレート・指示文を評価経路で決める。

    行の ``template_id`` があれば評価経路と同じくそれを優先する。
    未知のテンプレート・言語・色と、使えるカメラ入力の欠落は
    ValueError にし、暗黙の代替へは落とさない。
    """
    _require(isinstance(input_features, dict),
             'input_features には辞書が必要です')
    _require(isinstance(task, dict), 'task には辞書が必要です')
    _text(default_template_id, 'default_template_id')
    _text(language, 'language')
    camera_keys = eval_vla._camera_keys(input_features)
    _require(camera_keys,
             'チェックポイントに observation.images.camera1 がありません')
    template_id = eval_vla._effective_template_id(task, default_template_id)
    _text(template_id, 'template_id')
    try:
        eval_vla._check_template_ids([task], default_template_id)
    except SystemExit as exc:
        raise ValueError(str(exc)) from exc
    try:
        instruction = eval_vla._task_instruction(task, template_id, language)
    except (KeyError, TypeError) as exc:
        raise ValueError(
            f'指示文を作れません（language={language!r}, '
            f'template_id={template_id!r}）: {exc}') from exc
    return dict(camera_keys=camera_keys, template_id=template_id,
                language=language, instruction=_text(instruction, 'instruction'))


def observation_batch(context, rendered):
    """描画済みの画像・関節状態と指示文を評価経路の観測バッチにする。

    画像と状態は複製も変換もせず同じオブジェクトを渡す。文脈の
    カメラは評価経路の選択を再計算して照合するため、評価経路が
    使わないカメラを後から足した文脈は受理しない。
    """
    _require(isinstance(context, dict) and context.keys() == _CONTEXT_KEYS,
             'context のキーに過不足があります')
    keys = context['camera_keys']
    _require(isinstance(keys, (list, tuple))
             and all(isinstance(key, str) for key in keys),
             'camera_keys には文字列の列が必要です')
    keys = tuple(keys)
    _require(keys and eval_vla._camera_keys(dict.fromkeys(keys)) == keys,
             'camera_keys が評価経路のカメラ選択と一致しません')
    _text(context['template_id'], 'template_id')
    _text(context['language'], 'language')
    _text(context['instruction'], 'instruction')
    _require(isinstance(rendered, (list, tuple)) and len(rendered) == 2,
             '描画結果には画像と関節状態の組が必要です')
    _require(all(value is not None for value in rendered),
             '描画結果の画像と関節状態はどちらも必要です')
    return eval_vla._observation_batch(keys, tuple(rendered),
                                       context['instruction'])


def delta_action(*, action, joints, action_mode):
    """明示された行動様式で、環境へ渡す増分行動を返す。

    ``absolute`` は評価経路と同じ ``act_common.delta_from_absolute``
    で現在の関節角との差にし、``delta`` はそのまま使う。丸めや
    クリップは加えず、非有限・次元違い・未知の様式だけを拒否する。
    """
    _require(action_mode in _ACTION_MODES,
             f'action_mode は {_ACTION_MODES} のいずれかが必要です')
    size = len(JOINT_NAMES)
    action = _vector(_jsonable(action), size, 'action')
    if action_mode == 'delta':
        return list(action)  # 評価経路と同じく関節角は使わない。
    joints = _vector(_jsonable(joints), size, 'joints')
    from . import act_common

    return _vector(_jsonable(act_common.delta_from_absolute(action, joints)),
                   size, 'delta_action')
