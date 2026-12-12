"""引き継ぎ梯子のタスク状態特徴の記録を検証する。"""

import numpy as np
import pytest

from so101_rl_env.eval_handover import TaskStateFeatureRecorder
from so101_rl_env.pickplace import ZONES, PickPlaceEnv


@pytest.fixture
def task_env():
    task = {'block_pos': np.array([0.30, 0.0, 0.02]), 'color': 'red'}
    env = PickPlaceEnv()
    env.reset(task)
    return env


def test_task_state_feature_recorder_disabled(task_env):
    recorder = TaskStateFeatureRecorder(enabled=False)
    assert recorder.compute(task_env) is None
    assert recorder.features == []


def test_task_state_feature_recorder_enabled(task_env):
    recorder = TaskStateFeatureRecorder(enabled=True)
    features = recorder.compute(task_env)
    assert features.shape == (5,)
    np.testing.assert_allclose(
        features[:3], ZONES['red'] - task_env.object_pos, atol=1e-6)
    np.testing.assert_array_equal(features[3:], [0.0, 0.0])

    task_env.attached = True
    features = recorder.compute(task_env)
    np.testing.assert_array_equal(features[3:], [1.0, 0.0])
    features = recorder.compute(task_env)
    assert features[4] == pytest.approx(1 / 200)
    assert len(recorder.features) == 3

    recorder.reset()
    features = recorder.compute(task_env)
    assert features[4] == 0.0
    assert len(recorder.features) == 1


def test_task_state_feature_recorder_drop_place(task_env):
    recorder = TaskStateFeatureRecorder(enabled=True, drop_place=True)
    full_recorder = TaskStateFeatureRecorder(enabled=True)

    for attached, expected in (
        (False, [0.0, 0.0]),
        (True, [1.0, 0.0]),
        (True, [1.0, 1 / 200]),
    ):
        task_env.attached = attached
        features = recorder.compute(task_env)
        assert features.shape == (2,)
        np.testing.assert_array_equal(features, full_recorder.compute(task_env)[3:5])
        np.testing.assert_allclose(features, expected)
