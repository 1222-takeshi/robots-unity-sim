"""環境（エピソード・報酬・方策）の単体テスト。ROS の通信は使わない。"""

import numpy as np
import pytest

from so101_rl_env.env import (MAX_STEPS, MAX_STEP_RAD, SUCCESS_BONUS,
                              So101ReachEnv)
from so101_rl_env.policies import jacobian_transpose_action, random_action
from so101_rl_env.targets import eval_targets


@pytest.fixture(scope='module')
def env():
    return So101ReachEnv()


def test_reset_obs_shape_and_home(env):
    obs = env.reset(target=[0.3, 0.0, 0.2])
    assert obs.shape == (15,)
    assert np.allclose(obs[:6], 0.0)          # 開始姿勢はホーム
    assert np.allclose(obs[9:12], [0.3, 0.0, 0.2])


def test_action_is_rate_limited(env):
    env.reset(target=[0.3, 0.0, 0.2])
    env.step(np.full(6, 1.0))                  # 大きすぎる指令
    assert np.allclose(env.q, MAX_STEP_RAD)    # 1ステップ 0.04 rad まで


def test_joint_limits_are_never_exceeded(env):
    env.reset(target=[0.3, 0.0, 0.2])
    for _ in range(200):
        env.step(np.full(6, MAX_STEP_RAD))
    assert np.all(env.q <= env.upper + 1e-12)
    assert env.q[0] == pytest.approx(env.upper[0])   # shoulder_pan は上限へ


def test_success_terminates_with_bonus(env):
    env.reset(target=[0.3, 0.0, 0.2])
    env.reset(target=env.tcp())                # 現在の手先が目標 = 成功済み
    _, reward, terminated, truncated, info = env.step(np.zeros(6))
    assert terminated and not truncated
    assert info['success']
    assert reward == pytest.approx(SUCCESS_BONUS)


def test_timeout_truncates(env):
    env.reset(target=[2.0, 0.0, 0.0])          # 届かない目標
    truncated = False
    for _ in range(MAX_STEPS):
        _, _, terminated, truncated, info = env.step(np.zeros(6))
        assert not terminated
    assert truncated and info['steps'] == MAX_STEPS


def test_reward_prefers_moving_closer(env):
    target = np.array([0.45, 0.1, 0.25])
    env.reset(target=target)
    _, reward_away, _, _, _ = env.step(np.array([0.04, 0, 0, 0, 0, 0]))
    env.reset(target=target)
    toward = jacobian_transpose_action(env.chain, env.q, target)
    _, reward_toward, _, _, _ = env.step(toward)
    assert reward_toward > reward_away


def test_reset_with_seed_is_deterministic(env):
    a = env.reset(seed=42)
    b = env.reset(seed=42)
    assert np.array_equal(a, b)


def test_eval_targets_are_fixed_and_reachable_sized(env):
    t1 = eval_targets(env.chain)
    t2 = eval_targets(env.chain)
    assert t1.shape == (100, 3)
    assert np.array_equal(t1, t2)
    # ベースからの距離がアームの最大リーチ（約 0.56 m）以内に収まる。
    assert np.all(np.linalg.norm(t1, axis=1) < 0.56)


def test_random_action_bounds():
    rng = np.random.default_rng(0)
    for _ in range(50):
        action = random_action(rng)
        assert action.shape == (6,)
        assert np.all(np.abs(action) <= MAX_STEP_RAD)


def test_jacobian_transpose_action_contract(env):
    target = np.array([0.3, -0.15, 0.3])
    env.reset(target=target)
    action = jacobian_transpose_action(env.chain, env.q, target)
    assert action.shape == (6,)
    assert np.all(np.abs(action) <= MAX_STEP_RAD + 1e-12)
    assert action[5] == 0.0                    # gripper は動かさない


def test_jacobian_transpose_reaches_sample_target(env):
    target = eval_targets(env.chain)[0]
    env.reset(target=target)
    info = {}
    for _ in range(MAX_STEPS):
        _, _, terminated, truncated, info = env.step(
            jacobian_transpose_action(env.chain, env.q, target))
        if terminated or truncated:
            break
    assert info['success']
