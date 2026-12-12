"""画像あり ACT 評価の単体テスト（torch / lerobot / MuJoCo は読まない）。"""

import numpy as np
import pytest

from so101_rl_env.act_common import checkpoint_image_keys, policy_image_array
from so101_rl_env.render_episode import frame_from_demo_record


def test_policy_image_array():
    rgb = np.array([[[0, 32, 255], [64, 128, 192]]], dtype=np.uint8)
    image = policy_image_array(rgb)
    assert image.shape == (3, 1, 2)
    assert image.dtype == np.float32
    expected = np.array([[[0, 64]], [[32, 128]], [[255, 192]]]) / 255.0
    np.testing.assert_allclose(image, expected)


@pytest.mark.parametrize('shape', [(2, 3), (2, 3, 4), (1, 2, 3, 3)])
def test_policy_image_array_invalid_shape(shape):
    with pytest.raises(ValueError):
        policy_image_array(np.zeros(shape, dtype=np.uint8))


def test_checkpoint_image_keys():
    features = {
        'observation.state': {'type': 'STATE', 'shape': [6]},
        'observation.images.camera2': {'type': 'VISUAL', 'shape': [3, 256, 256]},
        'observation.images.camera1': {'type': 'VISUAL', 'shape': [3, 256, 256]},
    }
    assert checkpoint_image_keys(features) == [
        'observation.images.camera1', 'observation.images.camera2']
    assert checkpoint_image_keys({'observation.state': features['observation.state']}) == []


def test_frame_from_demo_record():
    joints = [0.1, 0.2, 0.3, 0.4, 0.5, 1.0]
    frame = frame_from_demo_record(
        7, joints, [0.2, 0.1, 0.02, 0, 0, 1, 0], [0.19, 0.1, 0.02])
    assert frame.index == 7
    assert frame.timestamp == pytest.approx(0.14)
    np.testing.assert_array_equal(frame.joints, joints)
    np.testing.assert_array_equal(frame.position, [0.2, 0.1, 0.02])
    assert frame.color == 'blue'
    np.testing.assert_allclose(frame.relative, [0.01, 0, 0])
    # 閉じたグリッパが対象物の近くにあっても、単一フレームでは付着遷移はない。
    assert frame.attached is False


@pytest.mark.parametrize('shapes', [((1, 6), (7,), (3,)),
                                    ((6,), (10,), (3,)),
                                    ((6,), (7,), (2,))])
def test_frame_from_demo_record_invalid_shape(shapes):
    with pytest.raises(ValueError):
        frame_from_demo_record(0, *(np.zeros(shape) for shape in shapes))
