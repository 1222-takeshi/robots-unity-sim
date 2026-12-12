"""立て直し開始状態の控えと復元の単体テスト。"""

import json

import numpy as np
import pytest

from so101_rl_env.collect_recovery import attrs_differ, full_state_of
from so101_rl_env.pickplace import PickPlaceEnv
from so101_rl_env.recovery_snapshot import capture_snapshot, restore_snapshot

IDS = {'task_id': 'task-001', 'object_provenance': {'sha256': 'abc'}}
TASK = {'block_pos': np.array([0.25, 0.05, 0.02]), 'color': 'red'}
RESOLVED = {'start_center_m': np.array([0.20, 0.04, 0.05]),
            'start_rest_center_height_m': np.float64(0.05),
            'release_rest_center_height_m': 0.08, 'zone_center_m': None}
OTHER = {**TASK, 'zone_color': 'blue', '_resolved_object': RESOLVED}


def _env(task=TASK, attached=False, **attrs):
    env = PickPlaceEnv()
    env.reset(task)
    # float32 に丸めると変わる値。グリッパは閉じかけ。
    env.q = np.array([0.1, -0.2, 0.3, 1 / 3, -0.7, 0.45])
    env.steps, env.lift_streak, env.lift_achieved = 137, 51, True
    if attached:
        env.attached = True
        env.grasp_offset = np.array([0.004, -0.007, 0.011])
        env.object_pos = env.tcp() + env.grasp_offset
    vars(env).update(attrs)
    return env


def _set_or_delete(mapping, key, value):
    """... はキーの削除を表す。"""
    if value is ...:
        del mapping[key]
    else:
        mapping[key] = value


@pytest.mark.parametrize('task, attached', [(TASK, False), (TASK, True), (OTHER, True)])
def test_json_round_trip_restores_exactly_into_reused_env(task, attached):
    source = _env(task, attached, released=not attached)
    snapshot = capture_snapshot(source, task, **IDS)
    loaded = json.loads(json.dumps(snapshot, allow_nan=False))
    assert loaded == snapshot and loaded['source_step'] == 137
    assert loaded['state']['q'] == source.q.tolist()
    assert loaded['state']['q'] != source.q.astype(np.float32).tolist()
    # 別のタスクで使った env でも、前の状態は残らない。
    env = _env(OTHER if task is TASK else TASK, True)
    restore_snapshot(env, task, loaded, **IDS)
    expected = {**full_state_of(source), 'steps': 0}
    assert attrs_differ(expected, full_state_of(env)) == []
    for name in ('color', 'zone_color', 'start_rest_z', 'release_rest_z'):
        assert getattr(env, name) == getattr(source, name)
    np.testing.assert_array_equal(env.target_zone(), source.target_zone())
    np.testing.assert_array_equal(env.object_pos - env.tcp(), source.object_pos - source.tcp())


def test_saved_object_pos_is_not_recomputed_from_offset():
    source = _env(attached=True, object_pos=np.array([0.123456789, 0, 0.2]))
    assert not np.allclose(source.object_pos, source.tcp() + source.grasp_offset)
    env = restore_snapshot(PickPlaceEnv(), TASK, capture_snapshot(source, TASK, **IDS), **IDS)
    np.testing.assert_array_equal(env.object_pos, source.object_pos)


@pytest.mark.parametrize('task, ids', [
    (OTHER, {**IDS, 'task_id': 'task-002'}), (OTHER, {**IDS, 'object_provenance': {}}),
    ({**OTHER, 'color': 'green'}, IDS), ({**OTHER, 'zone_color': 'yellow'}, IDS),
    ({**OTHER, '_resolved_object': {**RESOLVED, 'release_rest_center_height_m': 0.09}}, IDS),
])
def test_restore_rejects_identity_mismatch_without_mutation(task, ids):
    snapshot = capture_snapshot(_env(OTHER), OTHER, **IDS)
    env = _env(attached=True)
    before = full_state_of(env)
    with pytest.raises(ValueError, match='一致しません'):
        restore_snapshot(env, task, snapshot, **ids)
    assert attrs_differ(before, full_state_of(env)) == []
    assert (env.color, env.zone_color) == ('red', 'red')


@pytest.mark.parametrize('section, key, value', [
    (None, 'schema_version', 2), (None, 'source_step', True), (None, 'source_step', -1),
    (None, 'source_step', ...), (None, 'extra', 0), ('state', 'extra', 0),
    ('state', 'released', ...), ('state', 'steps', 1), ('state', 'lift_streak', -1),
    ('state', 'attached', 1), ('state', 'q', [0.0] * 5), ('state', 'q', [10**400] * 6),
    ('state', 'object_pos', [0.0, 0.0, float('nan')]),
    ('state', 'grasp_offset', [0.0, 0.0, True]),
])
def test_restore_rejects_invalid_snapshot(section, key, value):
    snapshot = capture_snapshot(_env(), TASK, **IDS)
    _set_or_delete(snapshot[section] if section else snapshot, key, value)
    with pytest.raises(ValueError):
        restore_snapshot(PickPlaceEnv(), TASK, snapshot, **IDS)


@pytest.mark.parametrize('key, value', [
    ('color', 'pink'), ('start_center_m', ...), ('release_rest_center_height_m', float('inf')),
])
def test_malformed_task_is_rejected_without_mutation(key, value):
    snapshot = capture_snapshot(_env(OTHER), OTHER, **IDS)
    task = {**OTHER, '_resolved_object': dict(RESOLVED)}
    _set_or_delete(task if key in task else task['_resolved_object'], key, value)
    with pytest.raises(ValueError, match=f'{key}|非有限'):
        capture_snapshot(_env(OTHER), task, **IDS)
    env = _env(attached=True)
    before = {**vars(env), **full_state_of(env)}
    with pytest.raises(ValueError, match=f'{key}|非有限'):
        restore_snapshot(env, task, snapshot, **IDS)
    assert attrs_differ(before, {**vars(env), **full_state_of(env)}) == []


def test_restore_rejects_non_plain_env():
    wrapped = type('Wrapped', (PickPlaceEnv,), {})()
    snapshot = capture_snapshot(_env(), TASK, **IDS)
    with pytest.raises(ValueError, match='PickPlaceEnv'):
        restore_snapshot(wrapped, TASK, snapshot, **IDS)


@pytest.mark.parametrize('name, value', [
    ('color', 'green'), ('zone_color', 'yellow'), ('_target_zone', np.zeros(3)),
    ('start_rest_z', 0.02), ('release_rest_z', 0.02),
    ('object_pos', np.array([0.0, np.inf, 0.0])),
])
def test_capture_rejects_mislabeled_or_non_finite_env(name, value):
    with pytest.raises(ValueError):
        capture_snapshot(_env(OTHER, **{name: value}), OTHER, **IDS)
