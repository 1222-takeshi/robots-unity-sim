"""完全実演＋初期多様化の収集（collect_diverse_demos）の単体テスト。

torch / lerobot は読まない。教師は rl_model=None（決め打ちの
寄せのみ）で実行する。
"""

import numpy as np

from so101_rl_env import collect_diverse_demos as cd
from so101_rl_env.env import JOINT_NAMES
from so101_rl_env.kinematics import load_chain
from so101_rl_env.pickplace import PickPlaceEnv, generate_tasks
from so101_rl_env.urdf import default_urdf_path

GRIPPER = JOINT_NAMES.index('gripper')


def test_draw_perturbation_shape_bounds_determinism():
    rng1 = np.random.default_rng(20261222)
    rng2 = np.random.default_rng(20261222)
    d1 = cd.draw_perturbation(rng1)
    d2 = cd.draw_perturbation(rng2)
    assert d1.shape == (5,)
    assert np.all(np.abs(d1) <= cd.PERTURB_BOUND_RAD)
    assert np.array_equal(d1, d2)


def test_perturbed_q_keeps_gripper_and_clips():
    env = PickPlaceEnv()
    q = np.zeros(len(JOINT_NAMES))
    delta = np.full(5, 10.0)
    out = cd.perturbed_q(q, delta, env.lower, env.upper)
    assert out[GRIPPER] == 0.0
    assert np.all(out <= env.upper) and np.all(out >= env.lower)
    delta = np.array([0.01, -0.02, 0.03, -0.04, 0.05])
    out = cd.perturbed_q(q, delta, env.lower, env.upper)
    arm = [i for i in range(len(JOINT_NAMES)) if i != GRIPPER]
    assert np.allclose(out[arm], delta)


def test_reset_applies_perturbation_to_first_observation():
    from so101_rl_env.pickplace import PickPlaceEnv as Env
    chain = load_chain(default_urdf_path())
    task = generate_tasks(chain, seed=0, count=1)[0][0]
    delta = np.array([0.03, -0.01, 0.02, 0.0, -0.04])
    env = cd.PerturbedRecordingEnv(Env(), delta)
    obs = env.reset(task)
    expected = cd.perturbed_q(np.zeros(len(JOINT_NAMES)), delta,
                              env.lower, env.upper)
    assert np.allclose(obs[0:6], expected)
    assert obs[GRIPPER] == 0.0


def test_collect_records_full_episode_from_perturbed_start():
    chain = load_chain(default_urdf_path())
    task = generate_tasks(chain, seed=0, count=1)[0][0]
    delta = np.array([0.02, 0.01, -0.03, 0.02, 0.0])
    episodes, results = cd.collect([task], [delta], rl_model=None)
    assert results[0]['success']
    assert len(episodes) == 1
    ep = episodes[0]
    first_obs = ep['frames'][0][0]
    assert np.allclose(first_obs[0:6], ep['init_q'])
    entry = cd.episode_entry(ep)
    assert entry['source'] == 'full_demo'
    assert entry['steps'] == len(ep['frames'])
    assert entry['handover']['q'] == entry['init_q']
    assert entry['handover']['env_step'] == 0
    assert entry['handover']['object_pos'] == entry['block_pos']
