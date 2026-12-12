from types import SimpleNamespace

import numpy as np
import pytest

from so101_rl_env.diag_vla_chunks import make_noise, summarize_differences


def test_noise_is_deterministic_on_cpu():
    torch = pytest.importorskip('torch')
    config = SimpleNamespace(chunk_size=3, max_action_dim=8)
    noise = make_noise(config, 42, 'cpu')
    assert noise.shape == (1, 3, 8)
    assert torch.equal(noise, make_noise(config, 42, 'cpu'))
    assert not torch.equal(noise, make_noise(config, 43, 'cpu'))


def test_differences_keep_chunk_step_and_joint_axes():
    scale = np.arange(1, 13).reshape(3, 4)
    chunks = np.asarray([[scale * (zone + noise * 2) for noise in range(2)]
                         for zone in range(3)])
    summary = summarize_differences(chunks)
    assert summary['language']['pair_count'] == 6
    assert summary['noise']['pair_count'] == 3
    np.testing.assert_allclose(summary['language']['mean_abs'], scale * 4 / 3)
    np.testing.assert_allclose(summary['language']['max_abs'], scale * 2)
    np.testing.assert_allclose(summary['noise']['mean_abs'], scale * 2)


def test_single_seed_has_no_noise_pairs():
    summary = summarize_differences(np.zeros((3, 1, 2, 6)))
    assert summary['noise'] == {'pair_count': 0, 'mean_abs': None, 'max_abs': None}
