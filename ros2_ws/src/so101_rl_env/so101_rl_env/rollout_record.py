"""T3 の全状態ロールアウト記録の組み立て、検証と JSON 入出力。

前後の距離は手先と対象物中心の 3 次元距離。画像参照は推論観測時と
行動直後に分ける。行動直後の画像を記録しない場合は null を渡す。
action_before_gate と applied_action は delta 変換後、env.step 内の
クリップ前の増分行動。ゲート発火条件（距離・グリッパ指令）は未承認の
規則のため、この記録形式では検査しない。
"""

import json
import re
from pathlib import Path

from . import env
from .recovery_snapshot import _count, _jsonable, _require, _validated_state, _vector
from .run_manifest import canonical_json_bytes

SCHEMA_VERSION = 1
_RECORD = ('schema_version task_id task_fingerprint object_provenance provenance gate_profile '
           'initial_state steps first_attachment_step terminal')
_GATE = 'profile_label close_gate_radius_m gate_discard_chunk'
_STEP = ('step observation_image_ref post_action_image_ref distance_before_m distance_after_m '
         'action_before_gate applied_action gate_suppressed discarded_chunk_actions grasp_event '
         'release_event attachment_transition state_after terminated truncated')
_TERMINAL = 'success failure_stage steps lift_achieved object_pos placed_distance_m'


def _keys(value, fields, name):
    _require(isinstance(value, dict) and value.keys() == set(fields.split()),
             f'{name} のキーに過不足があります')


def _bools(value, fields):
    for key in fields.split():
        _require(type(value[key]) is bool, f'{key} は真偽値が必要です')


def _text(value, name):
    _require(isinstance(value, str) and value.strip(), f'{name} は非空文字列が必要です')


def _distance(value, name):
    _require(_vector([value], 1, name)[0] >= 0, f'{name} は非負の距離が必要です')


def _validate_gate(gate):
    _keys(gate, _GATE, 'gate_profile')
    _text(gate['profile_label'], 'profile_label')
    _bools(gate, 'gate_discard_chunk')
    radius = gate['close_gate_radius_m']
    if radius is not None:
        _require(_vector([radius], 1, 'close_gate_radius_m')[0] > 0, '半径は正値が必要です')
    _require(radius is not None or not gate['gate_discard_chunk'], 'チャンク破棄には半径が必要です')


def _validate_step(row, index, last, previous, gate):
    _keys(row, _STEP, 'step')
    _require(_count(row['step'], 'step') == index, 'step が連番ではありません')
    _text(row['observation_image_ref'], 'observation_image_ref')
    image = row['post_action_image_ref']
    if image is not None:
        _text(image, 'post_action_image_ref')
    for key in ('distance_before_m', 'distance_after_m'):
        _distance(row[key], key)
    action_size = len(env.JOINT_NAMES)
    before = _vector(row['action_before_gate'], action_size, 'action_before_gate')
    applied = _vector(row['applied_action'], action_size, 'applied_action')
    _bools(row, 'gate_suppressed grasp_event release_event terminated truncated')
    _require(not row['grasp_event'] or not previous['attached'], '付着中は grasp_event を記録できません')
    suppressed = row['gate_suppressed']
    _require(not suppressed or gate['close_gate_radius_m'] is not None, '抑止には半径が必要です')
    _require(suppressed or before == applied, '抑止なしで行動が変わっています')
    _require(not suppressed or before != applied, '抑止ありで行動が変わっていません')
    discarded = _count(row['discarded_chunk_actions'], 'discarded_chunk_actions')
    _require(not discarded or (suppressed and gate['gate_discard_chunk']), '破棄数が設定と不一致です')

    state = _validated_state(row['state_after'])
    _require(state['steps'] == index + 1, 'state_after.steps が step と不一致です')
    _require(not previous['lift_achieved'] or state['lift_achieved'],
             'lift_achieved は一度成立すると解除できません')
    transition = 'unchanged'
    if previous['attached'] != state['attached']:
        transition = 'attached' if state['attached'] else 'detached'
    _require(row['attachment_transition'] == transition, '付着遷移が状態と不一致です')
    _require(transition != 'attached' or row['grasp_event'], '付着には閉じイベントが必要です')
    _require(row['release_event'] == (transition == 'detached')
             and state['released'] == (previous['released'] or row['release_event']),
             '解放イベントが状態と不一致です')
    _require(row['terminated'] == row['release_event']
             and int(row['terminated']) + int(row['truncated']) == int(last),
             'terminated/truncated が終端と不一致です')
    return state


def _validate_terminal(terminal, state, first_attachment_step):
    _keys(terminal, _TERMINAL, 'terminal')
    _bools(terminal, 'success lift_achieved')
    _require(_count(terminal['steps'], 'terminal.steps') == state['steps']
             and terminal['lift_achieved'] == state['lift_achieved']
             and _vector(terminal['object_pos'], 3, 'terminal.object_pos') == state['object_pos'],
             '終端判定が最終状態と不一致です')
    stage = terminal['failure_stage']
    if terminal['success']:
        _require(stage is None and state['released'] and state['lift_achieved'],
                 '成功・失敗段階が不一致です')
    else:
        if first_attachment_step is None:
            allowed_stages = ('grasp',)
        elif not state['lift_achieved']:
            allowed_stages = ('lift',)
        elif not state['released']:
            allowed_stages = ('timeout',)
        else:
            # 解放済みでも制限時間外の judge_zone は timeout になり得る。
            allowed_stages = ('place', 'color', 'timeout')
        _require(stage in allowed_stages, 'failure_stage が付着・持ち上げ・解放状態と不一致です')
    distance = terminal['placed_distance_m']
    if state['released']:
        _distance(distance, 'placed_distance_m')
    else:
        _require(distance is None, '未解放時の placed_distance_m は null が必要です')


def validate_record(record):
    """記録を検証して JSON 型の写しを返す。step と初回付着は行動前の時計で数える。"""
    record = _jsonable(record)
    _keys(record, _RECORD, 'record')
    _require(_count(record['schema_version'], 'schema_version') == SCHEMA_VERSION, '未対応の版です')
    _text(record['task_id'], 'task_id')
    digest = record['task_fingerprint']
    _require(isinstance(digest, str) and re.fullmatch(r'[0-9a-f]{64}', digest),
             'task_fingerprint は T1a と同じ SHA-256 形式が必要です')
    _require(isinstance(record['provenance'], dict), 'provenance は辞書が必要です')
    _require(isinstance(record['object_provenance'], dict), 'object_provenance は辞書が必要です')
    gate = record['gate_profile']
    _validate_gate(gate)
    state = _validated_state(record['initial_state'])
    _require(state['steps'] == 0, 'initial_state.steps は 0 が必要です')
    _require(not (state['attached'] or state['released'] or state['lift_achieved']
                  or state['lift_streak']), 'initial_state はリセット直後の状態が必要です')
    rows = record['steps']
    _require(isinstance(rows, list) and rows, 'steps は非空の配列が必要です')
    first = None
    for index, row in enumerate(rows):
        state = _validate_step(row, index, index == len(rows) - 1, state, gate)
        if index > 0:
            _require(rows[index - 1]['distance_after_m'] == row['distance_before_m'],
                     'distance_before_m が前ステップの distance_after_m と不一致です')
        if first is None and row['attachment_transition'] == 'attached':
            first = index
    stored = record['first_attachment_step']
    if stored is not None:
        _count(stored, 'first_attachment_step')
    _require(stored == first, 'first_attachment_step が付着遷移と不一致です')
    _validate_terminal(record['terminal'], state, first)
    return record


def build_record(*, task_id, task_fingerprint, object_provenance, provenance, gate_profile,
                 initial_state, steps, first_attachment_step, terminal):
    """T1a の控えに含まれる ID、指紋、対象物定義の来歴を渡す。"""
    return validate_record(dict(
        schema_version=SCHEMA_VERSION, task_id=task_id, task_fingerprint=task_fingerprint,
        object_provenance=object_provenance, provenance=provenance,
        gate_profile=gate_profile, initial_state=initial_state,
        steps=steps, first_attachment_step=first_attachment_step, terminal=terminal))


def save_record(path, record):
    """検証済みの JSON を新規ファイルに保存する。"""
    payload = canonical_json_bytes(validate_record(record))
    with Path(path).open('xb') as target:
        target.write(payload)


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        _require(key not in result, f'JSON キーが重複しています: {key}')
        result[key] = value
    return result


def _reject_constant(value):
    raise ValueError(f'非有限の JSON 定数です: {value}')


def load_record(path):
    """JSON を読み込み、重複キーと非有限値を含めて検査する。"""
    with Path(path).open(encoding='utf-8') as source:
        return validate_record(json.load(source, object_pairs_hook=_unique_object,
                                         parse_constant=_reject_constant))
