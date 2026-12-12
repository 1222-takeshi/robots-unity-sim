"""指定置き場（zone_color）の読み書き・環境・成功判定の単体テスト。"""

import itertools
import json

import numpy as np
import pytest

from so101_rl_env.act_common import (judge_rollout, judge_rollout_zone,
                                     object_state)
from so101_rl_env.collect_corrections import restore_env, state_of
from so101_rl_env.collect_recovery import full_state_of, restore_full_env
from so101_rl_env.pickplace import (COLORS, MAX_STEPS, OBS_DIM,
                                    PLACE_RADIUS_M, ZONES, PickPlaceEnv,
                                    tasks_from_jsonable, tasks_to_jsonable)

BLOCK_POS = [0.25, 0.05, 0.02]


def _task(color='red', zone_color=None):
    task = {'block_pos': np.array(BLOCK_POS), 'color': color}
    if zone_color is not None:
        task['zone_color'] = zone_color
    return task


def test_tasks_jsonable_round_trip_keeps_zone_color():
    data = [{'block_pos': BLOCK_POS, 'color': 'red', 'zone_color': 'green'},
            {'block_pos': BLOCK_POS, 'color': 'blue', 'zone_color': 'blue'}]
    tasks = tasks_from_jsonable(json.loads(json.dumps(data)))
    assert [t['zone_color'] for t in tasks] == ['green', 'blue']
    assert tasks_to_jsonable(tasks) == data


def test_tasks_jsonable_without_zone_color_is_unchanged():
    data = [{'block_pos': BLOCK_POS, 'color': 'red'}]
    tasks = tasks_from_jsonable(data)
    assert set(tasks[0]) == {'block_pos', 'color'}
    assert tasks_to_jsonable(tasks) == data


def test_env_uses_zone_color_for_target_zone():
    env = PickPlaceEnv()
    assert env.zone_color == env.color
    obs = env.reset(_task('red', 'blue'))
    assert obs.shape == (OBS_DIM,) == (20,)
    np.testing.assert_array_equal(env.target_zone(), ZONES['blue'])
    np.testing.assert_array_equal(obs[16:19], ZONES['blue'])
    np.testing.assert_array_equal(obs[12:16], [1.0, 0.0, 0.0, 0.0])
    np.testing.assert_array_equal(object_state(env)[3:7], [1, 0, 0, 0])
    # 省略時は color と同じで、前のタスクの指定は残らない。
    obs = env.reset(_task('green'))
    assert env.zone_color == 'green'
    np.testing.assert_array_equal(obs[16:19], ZONES['green'])


def test_restore_keeps_zone_color():
    task = _task('red', 'yellow')
    env = PickPlaceEnv()
    env.reset(task)
    for restored in (restore_env(PickPlaceEnv(), task, state_of(env)),
                     restore_full_env(PickPlaceEnv(), task,
                                      full_state_of(env))):
        assert restored.zone_color == 'yellow'


def _env_state(position, released=True, lift_achieved=True, steps=100):
    env = PickPlaceEnv()
    env.object_pos = np.array(position, dtype=float)
    env.released = released
    env.lift_achieved = lift_achieved
    env.steps = steps
    return env


def _positions():
    """各置き場の中心・半径の内外と、どの置き場でもない位置。"""
    positions = [np.array([0.1, 0.0, 0.02])]
    for center in ZONES.values():
        for dx in (0.0, PLACE_RADIUS_M - 1e-6, PLACE_RADIUS_M + 1e-6):
            positions.append(center + np.array([dx, 0.0, 0.0]))
    return positions


@pytest.mark.parametrize('color', COLORS)
@pytest.mark.parametrize('explicit', (False, True))
def test_judge_zone_matches_judge_rollout_for_same_color(color, explicit):
    task = _task(color, color if explicit else None)
    stages = set()
    for position, released, lift, attached, steps in itertools.product(
            _positions(), (False, True), (False, True), (False, True),
            (100, MAX_STEPS)):
        env = _env_state(position, released, lift, steps)
        expected = judge_rollout(env, task, attached)
        # 段階名は同じ名前に対応する（color は指定と異なる置き場）。
        assert judge_rollout_zone(env, task, attached) == expected
        stages.add(expected['failure_stage'])
    assert stages == {None, 'grasp', 'lift', 'timeout', 'color', 'place'}


def test_judge_zone_uses_instructed_zone():
    task = _task('red', 'blue')
    result = judge_rollout_zone(_env_state(ZONES['blue']), task, True)
    assert result['success'] and result['failure_stage'] is None
    assert result['placed_distance_m'] == pytest.approx(0.0)
    # 対象物と同色でも、指定と異なる置き場は失敗。
    for other in ('red', 'green', 'yellow'):
        result = judge_rollout_zone(_env_state(ZONES[other]), task, True)
        assert not result['success']
        assert result['failure_stage'] == 'color'
    result = judge_rollout_zone(
        _env_state([0.1, 0.0, 0.02]), task, True)
    assert result['failure_stage'] == 'place'


def test_judge_zone_time_limit():
    task = _task('red', 'blue')
    assert judge_rollout_zone(
        _env_state(ZONES['blue'], steps=MAX_STEPS), task, True)['success']
    late = judge_rollout_zone(
        _env_state(ZONES['blue'], steps=MAX_STEPS + 1), task, True)
    assert not late['success']
    assert late['failure_stage'] == 'timeout'
