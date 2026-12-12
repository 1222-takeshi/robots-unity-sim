"""PickPlaceEnv への _resolved_object 伝播と generate_tasks の単体テスト。"""

import numpy as np
import pytest

from so101_rl_env import pickplace
from so101_rl_env.env import JOINT_NAMES, MAX_STEP_RAD
from so101_rl_env.object_definition_client import (
    DEFAULT_SURFACE_ID,
    RESOLVED_OBJECT_KEY,
)
from so101_rl_env.pickplace import (
    BLOCK_REST_Z,
    COLORS,
    GRIPPER_OPEN_THRESH,
    LIFT_HEIGHT_M,
    LIFT_HOLD_STEPS,
    OBS_DIM,
    ZONES,
    PickPlaceEnv,
    generate_tasks,
    task_zone_center,
    zone_center,
)


def _resolved_task(
    *,
    color='red',
    zone_color='blue',
    start_xy=(0.20, 0.04),
    start_z=0.05,
    release_z=0.08,
    zone_center_m=None,
    block_pos=None,
    start_surface_id='tray_start',
    release_surface_id='tray_release',
):
    start_center = [start_xy[0], start_xy[1], start_z]
    task = {
        'block_pos': np.array(
            start_center if block_pos is None else block_pos, dtype=float),
        'color': color,
        'zone_color': zone_color,
        RESOLVED_OBJECT_KEY: {
            'start_center_m': list(start_center),
            'start_rest_center_height_m': start_z,
            'release_rest_center_height_m': release_z,
            'zone_center_m': (
                None if zone_center_m is None else list(zone_center_m)),
            'start_surface_id': start_surface_id,
            'release_surface_id': release_surface_id,
        },
    }
    return task


def test_zone_center_default_and_custom_rest_z():
    for color in COLORS:
        default_center = zone_center(color)
        np.testing.assert_array_equal(default_center, ZONES[color])
        assert default_center[2] == pytest.approx(BLOCK_REST_Z)

        raised = zone_center(color, 0.08)
        np.testing.assert_array_equal(raised[:2], ZONES[color][:2])
        assert raised[2] == pytest.approx(0.08)


def test_task_zone_center_resolved_explicit_zone_center_returns_copy():
    fixed = np.array([0.17, -0.11, 0.08], dtype=float)
    task = _resolved_task(
        color='green',
        zone_color='yellow',
        release_z=0.08,
        zone_center_m=fixed,
    )
    task[RESOLVED_OBJECT_KEY]['zone_center_m'] = fixed

    center = task_zone_center(task)
    assert isinstance(center, np.ndarray)
    np.testing.assert_allclose(center, [0.17, -0.11, 0.08])
    center[0] = 999.0
    assert task[RESOLVED_OBJECT_KEY]['zone_center_m'][0] == pytest.approx(0.17)


def test_task_zone_center_resolved_without_fixed_zone_uses_release_height():
    task_with_zone_color = _resolved_task(
        color='red',
        zone_color='blue',
        release_z=0.08,
        zone_center_m=None,
    )
    center = task_zone_center(task_with_zone_color)
    assert isinstance(center, np.ndarray)
    np.testing.assert_allclose(center, zone_center('blue', 0.08))

    task_default_zone_color = _resolved_task(
        color='green',
        zone_color='blue',
        release_z=0.07,
        zone_center_m=None,
    )
    del task_default_zone_color['zone_color']
    center_default = task_zone_center(task_default_zone_color)
    np.testing.assert_allclose(center_default, zone_center('green', 0.07))
    center_default[2] = -1.0
    assert ZONES['green'][2] == pytest.approx(BLOCK_REST_Z)


def test_task_zone_center_without_resolved_object_returns_legacy_copy():
    legacy_same = {'block_pos': np.array([0.2, 0.0, BLOCK_REST_Z]), 'color': 'red'}
    center_same = task_zone_center(legacy_same)
    assert isinstance(center_same, np.ndarray)
    np.testing.assert_array_equal(center_same, ZONES['red'])
    center_same[0] = 123.0
    assert ZONES['red'][0] != 123.0

    legacy_other = {
        'block_pos': np.array([0.2, 0.0, BLOCK_REST_Z]),
        'color': 'red',
        'zone_color': 'yellow',
    }
    center_other = task_zone_center(legacy_other)
    np.testing.assert_array_equal(center_other, ZONES['yellow'])
    center_other[1] = -123.0
    assert ZONES['yellow'][1] != -123.0


def test_reset_uses_resolved_start_and_computed_release_zone():
    env = PickPlaceEnv()
    # block_pos と start_center_m が異なっても解決済み値（start_center_m）を正とする。
    task = _resolved_task(
        color='red',
        zone_color='blue',
        start_xy=(0.21, -0.03),
        start_z=0.05,
        release_z=0.08,
        zone_center_m=None,
        block_pos=[0.11, 0.12, 0.02],
    )
    obs = env.reset(task)

    assert obs.shape == (OBS_DIM,)
    expected_obj = np.array([0.21, -0.03, 0.05])
    expected_zone = zone_center('blue', 0.08)

    np.testing.assert_allclose(env.object_pos, expected_obj)
    np.testing.assert_allclose(obs[9:12], expected_obj)
    np.testing.assert_allclose(env.target_zone(), expected_zone)
    np.testing.assert_allclose(obs[16:19], expected_zone)
    assert obs[18] == pytest.approx(0.08)


def test_reset_uses_explicit_zone_center_m_when_given():
    env = PickPlaceEnv()
    fixed_zone = [0.17, -0.11, 0.08]
    task = _resolved_task(
        color='green',
        zone_color='yellow',
        start_z=0.05,
        release_z=0.08,
        zone_center_m=fixed_zone,
    )
    obs = env.reset(task)

    np.testing.assert_allclose(env.target_zone(), fixed_zone)
    np.testing.assert_allclose(obs[16:19], fixed_zone)
    assert obs[11] == pytest.approx(0.05)
    assert obs[18] == pytest.approx(0.08)


def test_release_uses_release_rest_height_and_keeps_xy():
    env = PickPlaceEnv()
    task = _resolved_task(start_z=0.05, release_z=0.08)
    env.reset(task)

    gripper_idx = JOINT_NAMES.index('gripper')
    env.attached = True
    env.object_pos = np.array([0.19, -0.06, 0.14])
    env.q[gripper_idx] = GRIPPER_OPEN_THRESH + 0.01

    action = np.zeros(len(JOINT_NAMES))
    action[gripper_idx] = -MAX_STEP_RAD
    obs, terminated, truncated, info = env.step(action)

    expected_pos = np.array([0.19, -0.06, 0.08])
    assert terminated is True
    assert truncated is False
    assert info['release_event'] is True
    assert info['attached'] is False
    np.testing.assert_allclose(env.object_pos, expected_pos)
    np.testing.assert_allclose(info['object_pos'], expected_pos)
    np.testing.assert_allclose(obs[9:12], expected_pos)


def test_lift_uses_start_rest_height_not_release_or_default():
    env = PickPlaceEnv()
    task = _resolved_task(start_z=0.05, release_z=0.08)

    # 0.12 = 開始 0.05 + 0.07（>= LIFT_HEIGHT_M=0.05）。
    # 解放高さ 0.08 基準では 0.04 で届かないため、開始側基準であることを区別できる。
    env.reset(task)
    assert 0.12 - 0.05 >= LIFT_HEIGHT_M
    assert 0.12 - 0.08 < LIFT_HEIGHT_M
    env.object_pos = np.array([0.20, 0.04, 0.12])
    zero = np.zeros(len(JOINT_NAMES))
    for _ in range(LIFT_HOLD_STEPS - 1):
        _, _, _, info = env.step(zero)
        assert info['lift_achieved'] is False
    _, _, _, info = env.step(zero)
    assert info['lift_achieved'] is True
    assert env.lift_achieved is True

    # 0.09 = 開始 0.05 + 0.04（< LIFT_HEIGHT_M=0.05）。
    # 既定 BLOCK_REST_Z=0.02 基準では 0.07 で届くため、既定値ではないことも確認する。
    env.reset(task)
    assert 0.09 - 0.05 < LIFT_HEIGHT_M
    assert 0.09 - BLOCK_REST_Z >= LIFT_HEIGHT_M
    env.object_pos = np.array([0.20, 0.04, 0.09])
    for _ in range(LIFT_HOLD_STEPS):
        _, _, _, info = env.step(zero)
    assert info['lift_achieved'] is False
    assert env.lift_achieved is False


def test_reset_to_legacy_task_clears_previous_resolved_state():
    env = PickPlaceEnv()
    env.reset(_resolved_task(
        color='red',
        zone_color='blue',
        start_z=0.05,
        release_z=0.08,
        zone_center_m=[0.17, -0.11, 0.08],
    ))

    legacy = {'block_pos': np.array([0.22, 0.01, BLOCK_REST_Z]),
              'color': 'green'}
    obs = env.reset(legacy)
    np.testing.assert_allclose(env.object_pos, legacy['block_pos'])
    np.testing.assert_allclose(env.target_zone(), ZONES['green'])
    np.testing.assert_allclose(obs[16:19], ZONES['green'])

    # 解放時の高さも BLOCK_REST_Z へ戻っていること。
    gripper_idx = JOINT_NAMES.index('gripper')
    env.attached = True
    env.object_pos = np.array([0.22, 0.01, 0.10])
    env.q[gripper_idx] = GRIPPER_OPEN_THRESH + 0.01
    action = np.zeros(len(JOINT_NAMES))
    action[gripper_idx] = -MAX_STEP_RAD
    _, terminated, _, info = env.step(action)
    assert terminated is True
    np.testing.assert_allclose(
        info['object_pos'], [0.22, 0.01, BLOCK_REST_Z])


@pytest.mark.parametrize('zone_center_m', [None, ZONES['yellow'].tolist()])
def test_reference_desk_backward_compatibility(zone_center_m):
    block_pos = np.array([0.22, -0.04, BLOCK_REST_Z])
    legacy_task = {
        'block_pos': block_pos.copy(),
        'color': 'red',
        'zone_color': 'yellow',
    }
    resolved_task = {
        'block_pos': block_pos.copy(),
        'color': 'red',
        'zone_color': 'yellow',
        RESOLVED_OBJECT_KEY: {
            'start_center_m': block_pos.tolist(),
            'start_rest_center_height_m': BLOCK_REST_Z,
            'release_rest_center_height_m': BLOCK_REST_Z,
            'zone_center_m': zone_center_m,
            'start_surface_id': DEFAULT_SURFACE_ID,
            'release_surface_id': DEFAULT_SURFACE_ID,
        },
    }

    env_legacy = PickPlaceEnv()
    env_resolved = PickPlaceEnv()
    obs_l = env_legacy.reset(legacy_task)
    obs_r = env_resolved.reset(resolved_task)
    np.testing.assert_array_equal(obs_l, obs_r)

    # 決め打ちの行動列（関節移動・グリッパ閉・持ち上げ方向移動・グリッパ開）。
    actions = (
        [[0.02, -0.02, 0.03, -0.01, 0.01, 0.04]] * 25
        + [[0.0, 0.02, -0.02, 0.01, 0.0, 0.0]] * 15
        + [[-0.01, 0.01, -0.01, 0.0, 0.0, -0.04]] * 25
    )
    for action in actions:
        step_l = env_legacy.step(action)
        step_r = env_resolved.step(action)
        np.testing.assert_array_equal(step_l[0], step_r[0])
        assert step_l[1] == step_r[1]
        assert step_l[2] == step_r[2]
        info_l, info_r = step_l[3], step_r[3]
        assert set(info_l) == set(info_r)
        for key in info_l:
            if isinstance(info_l[key], np.ndarray):
                np.testing.assert_array_equal(info_l[key], info_r[key])
            else:
                assert info_l[key] == info_r[key]


def test_generate_tasks_default_matches_explicit_reference_height():
    chain = PickPlaceEnv().chain
    tasks_default, candidates_default = generate_tasks(chain, seed=42, count=5)
    tasks_explicit, candidates_explicit = generate_tasks(
        chain, seed=42, count=5, start_rest_z=BLOCK_REST_Z)

    assert candidates_default == candidates_explicit
    assert len(tasks_default) == len(tasks_explicit) == 5
    for t_def, t_exp in zip(tasks_default, tasks_explicit):
        assert t_def['color'] == t_exp['color']
        np.testing.assert_array_equal(t_def['block_pos'], t_exp['block_pos'])
        assert t_def['block_pos'][2] == pytest.approx(BLOCK_REST_Z)


def test_generate_tasks_uses_start_rest_z_for_block_and_reachability(
    monkeypatch,
):
    chain = PickPlaceEnv().chain
    checked_z = []
    real_jt_reachable = pickplace.jt_reachable

    def spy_jt_reachable(c, target, *args, **kwargs):
        checked_z.append(float(target[2]))
        return real_jt_reachable(c, target, *args, **kwargs)

    monkeypatch.setattr(pickplace, 'jt_reachable', spy_jt_reachable)
    tasks, candidates = generate_tasks(
        chain, seed=7, count=3, start_rest_z=0.05)

    assert len(tasks) == 3
    assert len(checked_z) == candidates
    assert all(z == pytest.approx(0.05) for z in checked_z)
    assert all(t['block_pos'][2] == pytest.approx(0.05) for t in tasks)
