"""画像あり ACT の特徴定義の単体テスト（torch / lerobot は読まない）。"""

from so101_rl_env.act_common import image_feature_keys, image_policy_shape


def test_image_feature_keys_from_trial_features():
    features = {
        'observation.state': {'dtype': 'float32', 'shape': [6]},
        'observation.object_state': {'dtype': 'float32', 'shape': [10]},
        'action': {'dtype': 'float32', 'shape': [6]},
        'observation.images.camera1': {
            'dtype': 'video', 'shape': [256, 256, 3],
            'names': ['height', 'width', 'channels'],
        },
        'observation.images.extra': {'dtype': 'float32', 'shape': [1]},
        'timestamp': {'dtype': 'float32', 'shape': [1]},
    }
    assert image_feature_keys(features) == ['observation.images.camera1']


def test_image_feature_keys_without_images():
    assert image_feature_keys({'action': {'dtype': 'float32'}}) == []


def test_image_policy_shape_with_names():
    feature = {'shape': [256, 256, 3], 'names': ['height', 'width', 'channels']}
    assert image_policy_shape(feature) == (3, 256, 256)


def test_image_policy_shape_without_names():
    assert image_policy_shape({'shape': (480, 640, 3)}) == (3, 480, 640)
