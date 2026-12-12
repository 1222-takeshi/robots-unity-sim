"""控えから教師を実行する入口のテスト（掴みずれは合成値で、方策由来の成立は示さない）。"""

from functools import partial
import json

import numpy as np
import pytest

from so101_rl_env.collect_corrections import Float32RecordingEnv
from so101_rl_env.pickplace import (LIFT_HOLD_STEPS, MAX_STEPS, PLACE_RADIUS_M,
                                    ZONES, PickPlaceEnv, generate_tasks)
from so101_rl_env.recovery_snapshot import capture_snapshot, restore_snapshot
from so101_rl_env.teacher import Teacher, dls_action
from so101_rl_env.teacher_entry import run_teacher_entry

IDS = {'task_id': 'task-001', 'object_provenance': {'sha256': 'abc'}}
OFFSET = np.array([0.012, -0.015, 0.008])
HELD_Q = np.array([0.1, -0.2, 0.3, 0.3, 0.0, 1.0])
MISMATCH = 'terminal_mismatch'
_run = partial(run_teacher_entry, **IDS)


@pytest.fixture(scope='module')
def task():
    block = generate_tasks(PickPlaceEnv().chain, seed=7, count=1)[0][0]['block_pos']
    return {'block_pos': block, 'color': 'red', 'zone_color': 'blue'}


def _env(task, attached=False, **attrs):
    env = PickPlaceEnv()
    env.reset(task)
    if attached:
        env.q, env.attached = attrs.get('q', HELD_Q), True
        env.grasp_offset = attrs.get('grasp_offset', OFFSET)
        env.object_pos = env.tcp() + env.grasp_offset
    vars(env).update(attrs)
    return env


def _snapshot(env, task):
    env.steps = 700
    return json.loads(json.dumps(capture_snapshot(env, task, **IDS)))


def _assert_completed(task, snapshot, env, result):
    assert result['success'] and result['end_reason'] == 'success', result
    assert env.released and env.lift_achieved and not env.attached
    assert result['object_pos'] == env.object_pos.tolist()
    assert (result['steps'], result['released'], result['lift_achieved']) == (
        env.steps, env.released, env.lift_achieved)
    assert result['grasp_events'] == env.grasp_events
    assert result['release_events'] == env.release_events == 1
    dx, dy = env.object_pos[:2] - ZONES['blue'][:2]
    assert result['placed_distance_m'] == np.hypot(dx, dy) <= PLACE_RADIUS_M
    restored = restore_snapshot(PickPlaceEnv(), task, snapshot, **IDS)
    np.testing.assert_array_equal(env.frames[0][0], restored._obs())
    assert result['source_step'] == snapshot['source_step'] == 700
    assert result['steps'] == len(env.frames) <= MAX_STEPS


def test_unattached_completes_to_designated_zone(task):
    snapshot = _snapshot(_env(task, q=np.array([0.1, -0.2, 0.3, 0.2, 0.0, 0.0])), task)
    env, result = _run(task, snapshot, entry='unattached')
    _assert_completed(task, snapshot, env, result)
    assert result['grasp_events'] == 1


@pytest.mark.parametrize('streak', [0, 20])
def test_postgrasp_keeps_offset_and_lift_counter(task, monkeypatch, streak):
    # 教師で掴んでから、掴みずれを決まった値に差し替える。
    source, teacher = _env(task), Teacher()
    assert teacher._final_approach(source, task['block_pos'], None)
    teacher._set_gripper(source, 1.0, 100)
    assert source.attached
    source.grasp_offset = OFFSET
    source.object_pos = source.tcp() + OFFSET
    lift_point = task['block_pos'] + np.array([0.0, 0.0, 0.12])
    while source.lift_streak < streak:
        action = dls_action(source.chain, source.q, lift_point)
        source.step(teacher._gripper_hold(source, action, 1.0))
    snapshot = _snapshot(source, task)
    step = Float32RecordingEnv.step

    def check_first_step(env, action):
        if not env.frames:
            assert (env.steps, env.lift_streak) == (0, streak)
        return step(env, action)

    monkeypatch.setattr(Float32RecordingEnv, 'step', check_first_step)
    env, result = _run(task, snapshot, entry='postgrasp')
    _assert_completed(task, snapshot, env, result)
    assert result['grasp_events'] == 0
    np.testing.assert_array_equal(env.grasp_offset, OFFSET)
    for obs, _ in env.frames:
        np.testing.assert_allclose(obs[9:12] - obs[6:9], OFFSET, atol=1e-12)


def test_closed_unattached_within_tolerance_fails_as_grasp(task):
    # 既知の限界。寄せ許容内では開き直さず、閉閾値を跨がない。
    source = _env(task)
    assert Teacher()._final_approach(source, task['block_pos'], None)
    source.q[-1] = 1.0
    _, result = _run(task, _snapshot(source, task), entry='unattached')
    assert (result['end_reason'], result['placed_distance_m']) == ('grasp', None), result
    assert result['grasp_events'] == 0


@pytest.mark.parametrize('entry, attached, attrs, message', [
    ('auto', True, {}, '未知の entry'), ('postgrasp', True, {'released': True}, '解放済み'),
    ('postgrasp', True, {'lift_streak': LIFT_HOLD_STEPS}, '成立数'),
    ('unattached', False, {'released': True}, '解放済み'),
    ('unattached', False, {'lift_streak': 1}, '持ち上がって'),
    ('postgrasp', False, {}, '付着中'), ('unattached', True, {}, '未付着の状態'),
    ('postgrasp', True, {'q': np.array([0.1, -0.2, 0.3, 0.3, 0.0, 0.2])}, 'gripper'),
    ('postgrasp', True, {'object_pos': np.array([0.2, 0.0, 0.2])}, r'tcp \+ grasp_offset'),
    ('postgrasp', True, {'grasp_offset': np.array([0.0, 0.0, 0.031])}, '成立距離'),
    ('unattached', False, {'object_pos': np.array([0.2, 0.0, 0.02])}, 'block_pos と違'),
    ('unattached', False, {'grasp_offset': OFFSET}, '未付着なのに grasp_offset'),
    ('unattached', False, {'lift_achieved': True}, '未付着なのに lift_achieved'),
    ('unattached', False, {'moved_start': True}, 'start_center_m'),
])
def test_invalid_entry_is_rejected_before_teacher(
        task, monkeypatch, entry, attached, attrs, message):
    if 'moved_start' in attrs:
        resolved = {'start_center_m': task['block_pos'] + 0.01,
                    'start_rest_center_height_m': 0.02,
                    'release_rest_center_height_m': 0.02, 'zone_center_m': None}
        task, attrs = {**task, '_resolved_object': resolved}, {}
    snapshot = _snapshot(_env(task, attached, **attrs), task)
    monkeypatch.setattr(Teacher, 'takeover', None)
    monkeypatch.setattr(Teacher, '_finish_after_grasp', None)
    with pytest.raises(ValueError, match=message):
        _run(task, snapshot, entry=entry)


@pytest.mark.parametrize('broken, reason', [
    ({}, 'success'), ({'released': False}, MISMATCH),
    ({'lift_achieved': False}, MISMATCH), ({'attached': True}, MISMATCH),
    ({'object_pos': ZONES['red']}, MISMATCH), ({'steps': MAX_STEPS + 1}, MISMATCH),
    ({'grasp_events': 1}, MISMATCH), ({'release_events': 0}, MISMATCH),
    ({'released': False, 'claim': 'carry'}, 'carry'),
    ({'entry': 'unattached', 'grasp_events': 1}, 'success'),
    ({'entry': 'unattached'}, MISMATCH),
])
def test_terminal_state_is_checked(task, monkeypatch, broken, reason):
    overrides = dict(broken)
    entry = overrides.pop('entry', 'postgrasp')
    stage = overrides.pop('claim', None)

    def finish(self, env, *_):
        done = dict(object_pos=env.target_zone(), lift_achieved=True,
                    released=True, attached=False, release_events=1)
        for key, value in {**done, **overrides}.items():
            setattr(env if key.endswith('_events') else env._env, key, value)
        return {'success': stage is None, 'failure_stage': stage}

    monkeypatch.setattr(Teacher, 'takeover', finish)
    monkeypatch.setattr(Teacher, '_finish_after_grasp', finish)
    source = _env(task, attached=entry == 'postgrasp')
    _, result = _run(task, _snapshot(source, task), entry=entry)
    assert result['end_reason'] == reason
    assert result['success'] == (reason == 'success')
    assert result['failure_stage'] == (None if result['success'] else reason)
    assert (result['placed_distance_m'] is None) == (not result['released'])
