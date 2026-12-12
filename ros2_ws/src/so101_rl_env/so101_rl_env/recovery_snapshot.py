"""立て直しの開始状態の版付き控え（JSON 化可能）と復元（VLA-6 T1a）。"""

import hashlib
import math
import sys

import numpy as np

from .collect_recovery import full_state_of, restore_full_env
from .env import JOINT_NAMES
from .pickplace import BLOCK_REST_Z, COLORS, PickPlaceEnv, task_zone_center
from .run_manifest import canonical_json_bytes

SCHEMA_VERSION = 1
_SNAPSHOT_KEYS = {
    'schema_version', 'task_id', 'task_fingerprint', 'object_provenance', 'source_step', 'state'}
_VECTORS = {'q': len(JOINT_NAMES), 'object_pos': 3, 'grasp_offset': 3}
_BOOLS = ('attached', 'lift_achieved', 'released')
_COUNTS = ('steps', 'lift_streak')


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _jsonable(value):
    """numpy を含む入れ子を、非有限値を拒否しつつ JSON の型へ写す。"""
    if isinstance(value, (np.ndarray, np.generic)):
        value = value.tolist()
    if isinstance(value, dict):
        _require(all(isinstance(k, str) for k in value), 'キーが文字列でない')
        return {k: _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(v) for v in value]
    if isinstance(value, float):
        _require(math.isfinite(value), '非有限の数値は使えません')
    else:
        _require(value is None or isinstance(value, (bool, int, str)),
                 f'JSON 化できない型です: {type(value).__name__}')
    return value


def _vector(value, size, name):
    items = _jsonable(value)
    _require(isinstance(items, list) and len(items) == size
             and all(type(v) in (int, float) and abs(v) <= sys.float_info.max for v in items),
             f'{name} は有限な数値 {size} 個が必要です')
    return [float(v) for v in items]


def _count(value, name):
    _require(type(value) is int and value >= 0, f'{name} は非負の整数が必要です')
    return value


def _identity(task, task_id, object_provenance):
    """引数を env を変える前に検査し、タスクの指紋と定義の出所を返す。"""
    _require(isinstance(task_id, str) and task_id, 'task_id が空か文字列でない')
    _require(isinstance(object_provenance, dict), 'object_provenance が辞書でない')
    color = task.get('color')
    _require(color in COLORS and task.get('zone_color', color) in COLORS,
             'color・zone_color が未知の色です')
    resolved = task.get('_resolved_object')
    if resolved is not None:
        _require(isinstance(resolved, dict), '_resolved_object が辞書でない')
        _vector(resolved.get('start_center_m'), 3, 'start_center_m')
        for key in ('start_rest_center_height_m', 'release_rest_center_height_m'):
            _vector([resolved.get(key)], 1, key)
        if resolved.get('zone_center_m') is not None:
            _vector(resolved['zone_center_m'], 3, 'zone_center_m')
    payload = _jsonable({
        'block_pos': _vector(task.get('block_pos'), 3, 'block_pos'), 'color': color,
        'zone_color': task.get('zone_color', color), 'template_id': task.get('template_id'),
        '_resolved_object': resolved})
    digest = hashlib.sha256(canonical_json_bytes(payload)).hexdigest()
    return {'task_id': task_id, 'task_fingerprint': digest,
            'object_provenance': _jsonable(object_provenance)}


def _validated_state(state):
    """状態の欄を検査し、JSON の型の写しを返す。"""
    _require(isinstance(state, dict) and set(state) == {*_VECTORS, *_BOOLS, *_COUNTS},
             'state のキーに過不足があります')
    result = {k: _vector(state[k], n, k) for k, n in _VECTORS.items()}
    result.update({k: _count(state[k], k) for k in _COUNTS})
    for key in _BOOLS:
        _require(type(state[key]) is bool, f'{key} は真偽値が必要です')
        result[key] = state[key]
    return result


def _check_env_matches_task(env, task):
    """env のタスク由来の属性が task と違えば拒否する。"""
    resolved = task.get('_resolved_object')
    start_z = release_z = BLOCK_REST_Z
    if resolved is not None:
        start_z = float(resolved['start_rest_center_height_m'])
        release_z = float(resolved['release_rest_center_height_m'])
    _require(env.color == task['color']
             and env.zone_color == task.get('zone_color', task['color'])
             and np.array_equal(env.target_zone(), task_zone_center(task))
             and env.start_rest_z == start_z and env.release_rest_z == release_z,
             'env の色・置き場・静置高さが task と一致しません')


def capture_snapshot(env, task, *, task_id, object_provenance):
    """env の状態を控える。時計は 0 にし、採取時点は source_step に残す。"""
    identity = _identity(task, task_id, object_provenance)
    _check_env_matches_task(env, task)
    state = full_state_of(env)
    source_step = _count(state['steps'], 'source_step')
    state['steps'] = 0
    return {'schema_version': SCHEMA_VERSION, **identity,
            'source_step': source_step, 'state': _validated_state(state)}


def restore_snapshot(env, task, snapshot, *, task_id, object_provenance):
    """全検査後に復元する（失敗時は env 不変）。object_pos は再計算せず保存値を使う。"""
    _require(type(env) is PickPlaceEnv, '復元先は PickPlaceEnv に限ります')
    _require(isinstance(snapshot, dict) and set(snapshot) == _SNAPSHOT_KEYS,
             '控えのキーに過不足があります')
    version = snapshot['schema_version']
    _require(type(version) is int and version == SCHEMA_VERSION,
             f'未対応の schema_version です: {version!r}')
    for key, value in _identity(task, task_id, object_provenance).items():
        # 1・1.0・True を区別するため、正規化した JSON で比べる。
        _require(canonical_json_bytes(_jsonable(snapshot[key])) == canonical_json_bytes(value),
                 f'{key} が一致しません')
    _count(snapshot['source_step'], 'source_step')
    state = _validated_state(snapshot['state'])
    _require(state['steps'] == 0, 'state の steps は 0 が必要です')
    return restore_full_env(env, task, state)
