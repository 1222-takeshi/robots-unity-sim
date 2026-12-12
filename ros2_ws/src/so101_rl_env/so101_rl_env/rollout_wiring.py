"""注入された方策・環境で全状態記録と画像実体をつなぐ実行配線。

方策、環境、描画、ゲート、画像採番、終端判定の実体は持たず、
呼び出し側が明示注入したものだけを呼ぶ。ゲート規則・採番方式・
画像形式・上限ステップ数に暗黙の既定値はなく、未承認のゲート
周辺規則や未確定の採番・形式をここで固定しない。記録の検証は
``rollout_record``、画像実体の保存・照合は
``rollout_image_store`` を必ず通す。

注入の契約は次のとおり。

- ``environment.full_state()``: 完全状態の辞書。
  ``environment.distance_m()``: 手先と対象物中心の3次元距離。
  ``environment.step(action)``: ``terminated`` / ``truncated`` /
  ``grasp_event`` だけを持つ辞書。
- ``render(kind, step, state)``: ``kind`` は ``observation`` か
  ``post_action``。``image_bytes``（保存する不透明なバイト列）と
  ``rendered``（方策へそのまま渡す描画結果）だけを持つ辞書。
  観測画像と方策入力を同じ描画から取るため、両者を一度に受ける。
- ``policy_action(step, rendered, state)``: ゲート適用前の増分行動。
- ``apply_gate(action, distance_m, gate_profile)``:
  ``applied_action`` / ``suppressed`` / ``discarded_chunk_actions``
  だけを持つ辞書。
- ``image_reference(kind, step)``: 画像参照文字列。
- ``judge(final_state, ever_attached)``: 記録形式の終端判定辞書。

環境のリセットと方策の初期化（行動チャンクを含む）は呼び出し側の
責務で、開始状態はリセット直後であること。``image_bytes`` と
``rendered`` は同じフレーム由来であること。``environment.step``
以外の注入関数は環境を進めたり変えたりしないこと（状態と距離は
行動の直前・直後描画の後にも再確認する）。
"""

from copy import deepcopy
import os
from pathlib import Path
import shutil

from .exclusion_manifest import _require
from . import env
from .recovery_snapshot import _count, _jsonable, _validated_state, _vector
from .rollout_image_store import save_rollout_images
from .rollout_record import _validate_gate, build_record, save_record, validate_record

_STEP_KEYS = {'terminated', 'truncated', 'grasp_event'}
_RENDER_KEYS = {'image_bytes', 'rendered'}
_GATE_KEYS = {'applied_action', 'suppressed', 'discarded_chunk_actions'}


def _exact(value, keys, name):
    _require(isinstance(value, dict) and value.keys() == keys,
             f'{name} のキーに過不足があります')
    return value


def _state(environment):
    return _validated_state(_jsonable(environment.full_state()))


def _image(images, render, image_reference, kind, step, state):
    result = _exact(render(kind, step, deepcopy(state)), _RENDER_KEYS, '描画結果')
    payload = result['image_bytes']
    _require(isinstance(payload, (bytes, bytearray)) and payload,
             '画像実体は空でないバイト列が必要です')
    payload = bytes(payload)  # 次の注入呼び出しより前に確定する。
    ref = image_reference(kind, step)
    _require(isinstance(ref, str) and ref.strip(), '画像参照は非空文字列が必要です')
    _require(images.setdefault(ref, payload) == payload,
             f'同じ画像参照に異なる実体があります: {ref!r}')
    return ref, result['rendered']


def _distance(environment):
    value = _vector([_jsonable(environment.distance_m())], 1, 'distance_m')[0]
    _require(value >= 0, 'distance_m は非負の距離が必要です')
    return value


def _checked_gate(before, gated, profile):
    """環境へ適用する前に、記録形式と同じ整合条件でゲート結果を確定する。"""
    applied = _vector(gated['applied_action'], len(env.JOINT_NAMES), 'applied_action')
    suppressed = gated['suppressed']
    _require(type(suppressed) is bool, 'suppressed は真偽値が必要です')
    discarded = _count(gated['discarded_chunk_actions'], 'discarded_chunk_actions')
    _require(not suppressed or profile['close_gate_radius_m'] is not None,
             '抑止には半径が必要です')
    _require(suppressed or before == applied, '抑止なしで行動が変わっています')
    _require(not suppressed or before != applied, '抑止ありで行動が変わっていません')
    _require(not discarded or (suppressed and profile['gate_discard_chunk']),
             '破棄数が設定と不一致です')
    return applied, suppressed, discarded


def run_recorded_rollout(*, task_id, task_fingerprint, object_provenance,
                         provenance, gate_profile, max_steps,
                         capture_post_action_image, environment, render,
                         policy_action, apply_gate, image_reference, judge):
    """終端まで実行し、検証済み記録と「参照→バイト列」を返す。

    環境が ``max_steps`` 以内に終端しなければ例外にし、部分記録は
    返さない。各ステップの開始状態と距離が直前の行動直後と一致
    することも検査する。
    """
    gate_profile = _jsonable(deepcopy(gate_profile))
    _validate_gate(gate_profile)
    _require(type(max_steps) is int and max_steps > 0,
             'max_steps は正の整数が必要です')
    _require(type(capture_post_action_image) is bool,
             'capture_post_action_image は真偽値が必要です')
    for name, value in (('render', render), ('policy_action', policy_action),
                        ('apply_gate', apply_gate),
                        ('image_reference', image_reference), ('judge', judge)):
        _require(callable(value), f'{name} は呼び出し可能である必要があります')

    initial = _state(environment)
    previous, images, rows, first = initial, {}, [], None
    previous_distance = None
    for step in range(max_steps):
        state = _state(environment)
        _require(state == previous, 'ステップ開始状態が直前の状態と不一致です')
        distance = _distance(environment)
        _require(previous_distance is None or distance == previous_distance,
                 'ステップ開始距離が直前の距離と不一致です')
        observation_ref, rendered = _image(
            images, render, image_reference, 'observation', step, state)
        before = _vector(policy_action(step, rendered, deepcopy(state)),
                         len(env.JOINT_NAMES), 'action_before_gate')
        gated = _exact(apply_gate(deepcopy(before), distance,
                                  deepcopy(gate_profile)), _GATE_KEYS, 'ゲート結果')
        applied, suppressed, discarded = _checked_gate(before, gated, gate_profile)
        _require(_state(environment) == state and _distance(environment) == distance,
                 '行動直前の状態・距離が観測時点と不一致です')
        outcome = dict(_exact(environment.step(deepcopy(applied)),
                              _STEP_KEYS, '環境結果'))
        for key in _STEP_KEYS:
            _require(type(outcome[key]) is bool, f'{key} は真偽値が必要です')
        after = _state(environment)
        distance_after = _distance(environment)
        post_ref = None
        if capture_post_action_image:
            post_ref, _ = _image(images, render, image_reference,
                                 'post_action', step, after)
            _require(_state(environment) == after
                     and _distance(environment) == distance_after,
                     '行動直後描画の後の状態・距離が不一致です')
        transition = 'unchanged'
        if state['attached'] != after['attached']:
            transition = 'attached' if after['attached'] else 'detached'
        if first is None and transition == 'attached':
            first = step
        rows.append(dict(
            step=step, observation_image_ref=observation_ref,
            post_action_image_ref=post_ref, distance_before_m=distance,
            distance_after_m=distance_after, action_before_gate=before,
            applied_action=applied, gate_suppressed=suppressed,
            discarded_chunk_actions=discarded,
            grasp_event=outcome['grasp_event'],
            release_event=transition == 'detached',
            attachment_transition=transition, state_after=after,
            terminated=outcome['terminated'], truncated=outcome['truncated']))
        previous, previous_distance = after, distance_after
        if outcome['terminated'] or outcome['truncated']:
            break
    else:
        raise ValueError('max_steps 以内に環境が終端しませんでした')

    record = build_record(
        task_id=task_id, task_fingerprint=task_fingerprint,
        object_provenance=object_provenance, provenance=provenance,
        gate_profile=gate_profile, initial_state=initial, steps=rows,
        first_attachment_step=first,
        terminal=judge(deepcopy(previous), first is not None))
    return record, images


def save_recorded_rollout(record_path, image_directory, record, images):
    """記録と画像実体を新規の保存先にだけ一式で保存する。

    どちらかが既にあれば何も作らない。記録の保存に失敗したら、
    この呼び出しで作った画像ディレクトリと途中の記録を片付けて
    再試行できるようにする。二つのパスの原子的な公開ではない。
    """
    record = validate_record(record)
    record_path, image_directory = Path(record_path), Path(image_directory)
    _require(not os.path.lexists(record_path)
             and not os.path.lexists(image_directory),
             '記録と画像の保存先はどちらも新規である必要があります')
    save_rollout_images(image_directory, record, images)
    try:
        save_record(record_path, record)
    except BaseException:
        shutil.rmtree(image_directory, ignore_errors=True)
        if os.path.lexists(record_path) and not record_path.is_dir():
            record_path.unlink()
        raise
