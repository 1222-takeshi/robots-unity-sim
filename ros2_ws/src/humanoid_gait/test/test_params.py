"""歩容パラメータの読み元（params.py）: 既定値・YAML・検証の確認。"""
import os

import pytest

from humanoid_gait import params
from humanoid_gait.gait import GaitConfig

CONFIG_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                           'config', 'gait_params.yaml')


def test_defaults_match_config_class():
    values = params.default_values()
    cfg = GaitConfig()
    assert values['steps_per_cycle'] == cfg.steps_per_cycle
    assert values['phase_offset'] == list(cfg.phase_offset)
    assert set(values) == set(params.FIELDS)


def test_config_file_matches_defaults():
    cfg = params.load_config_file(CONFIG_YAML)
    assert cfg.steps_per_cycle == GaitConfig().steps_per_cycle
    assert cfg.phase_offset == GaitConfig().phase_offset


def test_partial_override_keeps_other_defaults():
    cfg = params.config_from_values({'steps_per_cycle': 80})
    assert cfg.steps_per_cycle == 80
    assert cfg.phase_offset == GaitConfig().phase_offset


def test_unknown_key_rejected():
    with pytest.raises(ValueError):
        params.config_from_values({'stride_mm': 30.0})


def test_invalid_values_rejected():
    with pytest.raises(ValueError):
        params.config_from_values({'steps_per_cycle': 0})
    with pytest.raises(ValueError):
        params.config_from_values({'steps_per_cycle': 2.5})
    with pytest.raises(ValueError):
        params.config_from_values({'phase_offset': [0.0]})
    with pytest.raises(ValueError):
        params.config_from_values({'phase_offset': [0.0, float('nan')]})
