"""学習時の目標サンプリング（重点配分）の単体テスト。

numpy と自前の軽いモジュールだけに依存する（gymnasium や
stable-baselines3 は読まない）。
"""

import numpy as np
import pytest

from so101_rl_env.kinematics import load_chain
from so101_rl_env.targets import (sample_target, sample_training_target,
                                  target_azimuth_deg)
from so101_rl_env.urdf import default_urdf_path


@pytest.fixture(scope='module')
def chain():
    return load_chain(default_urdf_path())


def test_azimuth_deg_cardinal_directions():
    assert target_azimuth_deg([1.0, 0.0, 0.0]) == pytest.approx(0.0)
    assert target_azimuth_deg([0.0, 1.0, 0.0]) == pytest.approx(90.0)
    assert target_azimuth_deg([-1.0, 0.0, 0.0]) == pytest.approx(180.0)
    assert target_azimuth_deg([0.0, -1.0, 0.0]) == pytest.approx(-90.0)


def test_zero_hard_fraction_matches_sample_target(chain):
    # 重点配分なし（既定）では、従来の一様サンプリングと完全に同じ列。
    rng_a = np.random.default_rng(42)
    rng_b = np.random.default_rng(42)
    for _ in range(5):
        assert np.allclose(sample_training_target(rng_a, chain, 0.0),
                           sample_target(rng_b, chain))


def test_full_hard_fraction_stays_in_hard_region(chain):
    rng = np.random.default_rng(7)
    for _ in range(20):
        target = sample_training_target(rng, chain, 1.0)
        assert abs(target_azimuth_deg(target)) >= 90.0


def test_hard_region_is_reachable_in_training_distribution(chain):
    # 苦手領域そのものが一様サンプリングでも一定割合は出ること
    # （重点配分の前提。第3ラウンドの事前登録の実測では約11%）。
    rng = np.random.default_rng(0)
    n = 500
    hits = sum(1 for _ in range(n)
               if abs(target_azimuth_deg(sample_target(rng, chain))) > 100.0)
    assert 0.02 < hits / n < 0.30
