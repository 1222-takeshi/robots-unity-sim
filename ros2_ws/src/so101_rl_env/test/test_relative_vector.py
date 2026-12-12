"""相対ベクトル（対象物位置 − 手先位置）の観測オプションのテスト。"""

from types import SimpleNamespace

import numpy as np
import pytest

from so101_rl_env.act_common import (DATASET_OBJECT_KEY, POLICY_ENV_KEY,
                                     RELATIVE_NAMES, STATE_KEY,
                                     dataset_object_shape,
                                     include_relative_from_shape,
                                     object_state, policy_observation)
from so101_rl_env.collect_demos import split_obs
from so101_rl_env.env import JOINT_NAMES, MAX_STEP_RAD
from so101_rl_env.pickplace import COLORS, OBS_DIM, PickPlaceEnv
from so101_rl_env.write_lerobot import FEATURES, build_features


@pytest.fixture
def raw_obs():
    return np.linspace(-1.0, 1.0, OBS_DIM) ** 3


def test_split_obs_default_unchanged(raw_obs):
    obs = raw_obs.astype(np.float32)
    state, obj = split_obs(raw_obs)
    np.testing.assert_array_equal(state, obs[0:6])
    np.testing.assert_array_equal(
        obj, np.concatenate([obs[9:12], obs[12:16]]))
    assert obj.dtype == np.float32


def test_split_obs_with_relative(raw_obs):
    obs = raw_obs.astype(np.float32)
    state, obj = split_obs(raw_obs, include_relative=True)
    base_state, base_obj = split_obs(raw_obs)
    np.testing.assert_array_equal(state, base_state)
    assert obj.shape == (10,)
    assert obj.dtype == np.float32
    np.testing.assert_array_equal(obj[:7], base_obj)
    np.testing.assert_array_equal(obj[7:], obs[9:12] - obs[6:9])


def test_env_observation_with_and_without_relative():
    env = PickPlaceEnv()
    env.reset({'block_pos': np.array([0.2, 0.05, 0.02]), 'color': 'blue'})
    # ホーム姿勢から動かして、手先位置が現在の関節に追従することも見る
    for _ in range(5):
        env.step(np.full(len(JOINT_NAMES), MAX_STEP_RAD))

    onehot = np.zeros(len(COLORS), dtype=np.float32)
    onehot[COLORS.index('blue')] = 1.0
    expected = np.concatenate([env.object_pos.astype(np.float32), onehot])

    base = object_state(env)
    assert base.shape == (7,)
    np.testing.assert_array_equal(base, expected)

    extended = object_state(env, include_relative=True)
    assert extended.shape == (10,)
    assert extended.dtype == np.float32
    np.testing.assert_array_equal(extended[:7], base)
    assert np.allclose(extended[7:], env.object_pos - env.tcp())

    default = policy_observation(env)
    np.testing.assert_array_equal(default[POLICY_ENV_KEY], base)
    with_relative = policy_observation(env, include_relative=True)
    np.testing.assert_array_equal(with_relative[POLICY_ENV_KEY], extended)
    np.testing.assert_array_equal(with_relative[STATE_KEY],
                                  default[STATE_KEY])

    # 学習データ側（生観測からの変換）と評価側の作り方が一致する
    _, from_raw = split_obs(env._obs(), include_relative=True)
    assert np.allclose(from_raw, extended, atol=1e-6)


def test_build_features():
    assert build_features() == FEATURES
    extended = build_features(include_relative=True)
    obj = extended[DATASET_OBJECT_KEY]
    base = FEATURES[DATASET_OBJECT_KEY]
    assert obj['shape'] == (10,)
    assert obj['names'][:7] == base['names']
    assert obj['names'][7:] == RELATIVE_NAMES
    # 元の定義は書き換わらない
    assert base['shape'] == (7,)
    assert len(base['names']) == 7
    for key in ('observation.state', 'action'):
        assert extended[key] == FEATURES[key]


def test_include_relative_from_shape():
    assert include_relative_from_shape((7,)) is False
    assert include_relative_from_shape((10,)) is True
    with pytest.raises(ValueError):
        include_relative_from_shape((8,))


@pytest.mark.parametrize('shape', [(7,), (10,)])
def test_dataset_object_shape(shape):
    base_ds = SimpleNamespace(meta=SimpleNamespace(
        features={DATASET_OBJECT_KEY: {'shape': list(shape)}}))
    assert dataset_object_shape(base_ds) == shape
