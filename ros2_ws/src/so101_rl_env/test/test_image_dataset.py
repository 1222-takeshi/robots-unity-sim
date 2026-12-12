import json
import os

import numpy as np
import pytest

from so101_rl_env.collect_demos import RecordingEnv, split_obs
from so101_rl_env.render_episode import frames_from_raw_obs
from so101_rl_env.write_lerobot import IMAGE_KEY, build_features, main


def test_image_features():
    assert IMAGE_KEY not in build_features()
    expected = {
        'dtype': 'video',
        'shape': (256, 256, 3),
        'names': ['height', 'width', 'channels'],
    }
    assert build_features(include_images=True)[IMAGE_KEY] == expected
    combined = build_features(include_relative=True, include_images=True)
    assert combined[IMAGE_KEY] == expected
    assert combined['observation.object_state']['shape'] == (10,)


def test_frames_from_raw_obs():
    obs = np.zeros((2, 20))
    obs[:, :5] = np.arange(5)
    obs[:, 5] = [.1, .85]
    obs[:, 6:9] = [.23, .15, .02]
    obs[:, 9:12] = [.24, .15, .02]
    obs[0, 12] = obs[1, 14] = 1
    frames = frames_from_raw_obs(obs)
    assert isinstance(frames, tuple)
    assert [f.index for f in frames] == [0, 1]
    assert [f.timestamp for f in frames] == [0, .02]
    assert [f.color for f in frames] == ['red', 'blue']
    assert [f.attached for f in frames] == [False, True]
    for f in frames:
        np.testing.assert_array_equal(f.joints, obs[f.index, :6])
        np.testing.assert_array_equal(f.position, [.24, .15, .02])
        np.testing.assert_allclose(f.relative, [.01, 0, 0])


class DummyEnv:
    def reset(self, task):
        self.value = 1
        return np.array([self.value])

    def step(self, action):
        self.value += 1
        return np.array([self.value]), False, False, {}


@pytest.mark.parametrize('include_images', [True, False])
def test_recording_image_alignment(include_images):
    def image_fn(obs):
        return np.full((2, 2, 3), obs[0], dtype=np.uint8)

    env = RecordingEnv(DummyEnv(), image_fn if include_images else None)
    env.reset(None)
    env.step([2])
    env.step([3])
    assert len(env.frames) == 2
    assert all(isinstance(frame, tuple) and len(frame) == 2 for frame in env.frames)
    assert [obs[0] for obs, _ in env.frames] == [1, 2]
    assert len(env.images) == (2 if include_images else 0)
    for image, (obs, _) in zip(env.images, env.frames):
        np.testing.assert_array_equal(image, image_fn(obs))


def test_image_dataset_round_trip(tmp_path):
    os.environ.setdefault('MUJOCO_GL', 'egl')
    try:
        import mujoco  # noqa: F401
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError as exc:
        pytest.skip(str(exc))

    staging = tmp_path / 'staging'
    staging.mkdir()
    out = tmp_path / 'dataset'
    obs = np.zeros((5, 20), dtype=np.float32)
    obs[:, 9:12] = [.24, .15, .02]
    obs[:, 12] = 1
    action = np.zeros((5, 6), dtype=np.float32)
    np.savez_compressed(staging / 'episodes.npz', ep0_obs=obs, ep0_act=action,
                        ep1_obs=obs, ep1_act=action)
    (staging / 'collection_summary.json').write_text(json.dumps({
        'episodes': [{'color': 'red', 'steps': len(obs)} for _ in range(2)],
    }))

    assert main(['--staging', str(staging), '--out', str(out),
                 '--include-images', '--include-relative-vector']) == 0
    dataset = LeRobotDataset(repo_id='local/so101_pick_place_sim_v1', root=out)
    assert dataset.num_episodes == 2
    assert dataset.num_frames == 10
    for i in range(dataset.num_frames):
        sample = dataset[i]
        assert tuple(sample[IMAGE_KEY].shape) == (3, 256, 256)
        state, object_state = split_obs(obs[i % len(obs)], include_relative=True)
        np.testing.assert_array_equal(sample['observation.state'], state)
        np.testing.assert_array_equal(sample['observation.object_state'], object_state)
        np.testing.assert_array_equal(sample['action'], action[i % len(action)])
