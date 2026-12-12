"""歩容パラメータの読み元（params.py）: 既定値が参照実装と同値であること、
YAML と辞書からの差し替え、不正な値の拒否を見る。
"""
import os

import pytest

from quadruped_gait import params
from quadruped_gait.gait import GaitConfig, generate_cycle

CONFIG_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                           'config', 'gait_params.yaml')


def test_defaults_match_reference_config():
    ref = GaitConfig()
    values = params.default_values()
    assert values['l1_mm'] == ref.geo.l1 == 50.0
    assert values['l2_mm'] == ref.geo.l2 == 60.0
    assert values['hip_height_mm'] == ref.hip_height == 95.0
    assert values['stride_mm'] == ref.stride == 36.0
    assert values['step_height_mm'] == ref.step_height == 14.0
    assert values['duty'] == ref.duty == 0.5
    assert values['steps_per_cycle'] == ref.steps_per_cycle == 40
    assert values['elbow_sign'] == ref.elbow_sign == 1
    assert values['phase_offset'] == list(ref.phase_offset) == [0.0, 0.5, 0.5, 0.0]


def test_bundled_yaml_matches_reference_values():
    cfg = params.load_config_file(CONFIG_YAML)
    assert params.values_from_config(cfg) == params.default_values()
    assert generate_cycle(cfg) == generate_cycle(GaitConfig())


def test_partial_override_changes_only_given_fields():
    cfg = params.config_from_values({'stride_mm': 20.0})
    assert cfg.stride == 20.0
    assert cfg.hip_height == 95.0
    assert cfg.geo.l1 == 50.0


def test_roundtrip_values():
    values = params.default_values()
    values['stride_mm'] = 28.0
    values['phase_offset'] = [0.0, 0.5, 0.5, 0.0]
    cfg = params.config_from_values(values)
    assert params.values_from_config(cfg) == values


def test_unknown_key_rejected():
    with pytest.raises(ValueError):
        params.config_from_values({'servo_center': 90.0})


@pytest.mark.parametrize('bad', [
    {'l1_mm': 0.0},
    {'hip_height_mm': -1.0},
    {'stride_mm': -1.0},
    {'duty': 0.0},
    {'duty': 1.0},
    {'steps_per_cycle': 0},
    {'steps_per_cycle': 40.5},
    {'elbow_sign': 0},
    {'phase_offset': [0.0, 0.5]},
])
def test_invalid_values_rejected(bad):
    with pytest.raises(ValueError):
        params.config_from_values(bad)


def test_yaml_without_gait_section(tmp_path):
    path = tmp_path / 'params.yaml'
    path.write_text('stride_mm: 24.0\n')
    cfg = params.load_config_file(str(path))
    assert cfg.stride == 24.0
    assert cfg.hip_height == 95.0
