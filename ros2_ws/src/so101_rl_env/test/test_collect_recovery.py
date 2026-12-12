"""collect_recovery（第11ラウンド段階Bの統合収集）の単体テスト。

torch / lerobot は使わない範囲（層化組み合わせ、DART ノイズ、
状態の控えと復元、採取ループの骨格、ステージング結合）だけを
確認する。
"""

import json

import numpy as np
import pytest

from so101_rl_env.collect_corrections import restore_env, state_of
from so101_rl_env.collect_recovery import (NoiseEnv, attrs_differ,
                                           full_state_of, merge_staging,
                                           new_summary, restore_full_env,
                                           rollout_harvest,
                                           stratified_combos,
                                           make_stratified_state)
from so101_rl_env.env import JOINT_NAMES
from so101_rl_env.pickplace import PickPlaceEnv, generate_tasks

_GRIPPER_IDX = JOINT_NAMES.index('gripper')


def _task():
    env = PickPlaceEnv()
    tasks, _ = generate_tasks(env.chain, seed=7, count=1)
    return tasks[0]


def test_stratified_combos_deterministic():
    combos = stratified_combos()
    assert len(combos) == 3 * 8 * 3
    assert combos == stratified_combos()
    radii = {c[0] for c in combos}
    assert radii == {0.03, 0.045, 0.06}
    dzs = {c[2] for c in combos}
    assert dzs == {0.0, 0.02, 0.04}


class _StubEnv:
    def __init__(self):
        self.actions = []
        self.q = np.zeros(len(JOINT_NAMES))

    def step(self, action):
        self.actions.append(np.array(action, dtype=float))
        return None, False, False, {}


def test_noise_env_adds_noise_to_arm_only():
    stub = _StubEnv()
    env = NoiseEnv(stub, np.random.default_rng(0))
    action = np.zeros(len(JOINT_NAMES))
    for _ in range(50):
        env.step(action)
    executed = np.stack(stub.actions)
    # グリッパ次元にはノイズが乗らない
    assert np.all(executed[:, _GRIPPER_IDX] == 0.0)
    # アーム次元にはノイズが乗り、大きさは sigma の数倍以内
    arm = np.delete(executed, _GRIPPER_IDX, axis=1)
    assert np.abs(arm).max() > 0.0
    assert np.abs(arm).max() < 0.05
    # 属性は内側へ委譲される
    assert env.q is stub.q


def test_full_state_roundtrip():
    task = _task()
    env = PickPlaceEnv()
    env.reset(task)
    env.q = env.q + 0.01
    env.attached = True
    env.grasp_offset = np.array([0.001, -0.002, 0.003])
    env.lift_streak = 3
    env.lift_achieved = True
    state = full_state_of(env)
    other = PickPlaceEnv()
    restore_full_env(other, task, state)
    assert attrs_differ(full_state_of(env), full_state_of(other)) == []


def test_pregrasp_state_roundtrip():
    task = _task()
    env = PickPlaceEnv()
    env.reset(task)
    env.q = env.q - 0.02
    state = state_of(env)
    other = PickPlaceEnv()
    restore_env(other, task, state)
    assert attrs_differ(full_state_of(env), full_state_of(other)) == []


def test_make_stratified_state():
    task = _task()
    combo = (0.045, 0.0, 0.02)
    state = make_stratified_state(task, combo)
    assert state is not None
    assert state['steps'] == 0
    env = PickPlaceEnv()
    restore_env(env, task, state)
    block = np.array(task['block_pos'], dtype=float)
    target = block + np.array([0.045, 0.0, 0.02])
    assert np.linalg.norm(env.tcp() - target) <= 0.012
    # グリッパは開いたまま
    assert env.q[_GRIPPER_IDX] < 0.1


def test_rollout_harvest_with_idle_policy():
    task = _task()
    env = PickPlaceEnv()
    harvest = rollout_harvest(
        env, task, lambda e: np.zeros(len(JOINT_NAMES)))
    # 何もしない方策では採取候補は生まれず、成功もしない
    assert harvest['offset_states'] == []
    assert harvest['recovery'] is None
    assert harvest['postgrasp_state'] is None
    assert harvest['policy_success'] is False


def test_new_summary_shape():
    summary = new_summary()
    assert summary['recorded'] == {'offset_correction': 0,
                                    'recovery': 0, 'postgrasp': 0}
    assert summary['tasks_tried'] == 0


def test_merge_staging_appends(tmp_path):
    from so101_rl_env.collect_corrections import write_staging
    base_dir = tmp_path / 'base'
    merged_dir = tmp_path / 'merged'
    obs = np.zeros((5, 13), dtype=np.float32)
    act = np.zeros((5, 6), dtype=np.float32)
    base_sidecar = {
        'summary': {'successes_recorded': 1, 'composition': {'x': 1}},
        'episodes': [{'color': 'red', 'block_pos': [0.1, 0.0, 0.02]}]}
    write_staging(str(base_dir),
                  {'ep0_obs': obs, 'ep0_act': act}, base_sidecar)
    arrays = {'ep0_obs': obs * 2, 'ep0_act': act}
    sidecar = {'summary': {'recorded': {'offset_correction': 1}},
               'episodes': [{'color': 'blue',
                             'block_pos': [0.2, 0.1, 0.02]}]}
    merge_staging(str(base_dir), arrays, sidecar, str(merged_dir))
    with open(merged_dir / 'collection_summary.json') as f:
        merged = json.load(f)
    assert merged['summary']['successes_recorded'] == 2
    assert merged['summary']['composition']['base_episodes'] == 1
    assert merged['summary']['composition']['added_episodes'] == 1
    assert merged['summary']['base_composition'] == {'x': 1}
    assert len(merged['episodes']) == 2
    with np.load(merged_dir / 'episodes.npz') as data:
        assert set(data.files) == {'ep0_obs', 'ep0_act',
                                   'ep1_obs', 'ep1_act'}
        assert np.all(data['ep1_obs'] == 0.0)


if __name__ == '__main__':
    raise SystemExit(pytest.main([__file__, '-q']))
