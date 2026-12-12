"""序盤分岐の教師引き継ぎ収集（collect_early_branches）の単体テスト。

torch / lerobot は読まない（CI の pytest 環境に無いため）。方策は
ゼロ行動を返す代役に置き換える。
"""

import numpy as np

from so101_rl_env import collect_early_branches as ce
from so101_rl_env.env import JOINT_NAMES
from so101_rl_env.kinematics import load_chain
from so101_rl_env.pickplace import PickPlaceEnv, generate_tasks
from so101_rl_env.urdf import default_urdf_path


class ZeroRunner:
    """常にゼロ行動を返す代役（reset / act の形だけ合わせる）。"""

    def reset(self):
        pass

    def act(self, env):
        return np.zeros(len(JOINT_NAMES)), None


def _task():
    chain = load_chain(default_urdf_path())
    return generate_tasks(chain, seed=0, count=1)[0][0]


def test_rollout_snapshots_collects_steps_50_and_100():
    env = PickPlaceEnv()
    candidates = ce.rollout_snapshots(env, _task(), ZeroRunner())
    assert [c['chunk_index'] for c in candidates] == [1, 2]
    assert [c['env_step'] for c in candidates] == [50, 100]
    for c in candidates:
        assert np.array_equal(c['snapshot']['object_pos'],
                              np.asarray(_task()['block_pos'], dtype=float))


def test_branch_candidates_rejects_after_grasp_event():
    env = PickPlaceEnv()
    task = _task()
    env.reset(task)
    assert ce.branch_candidates(env, task, grasp_event_seen=True) is None
    assert ce.branch_candidates(env, task, grasp_event_seen=False)
    env.attached = True
    assert ce.branch_candidates(env, task, grasp_event_seen=False) is None


def test_episode_entry_fields():
    task = _task()
    trial = {'candidate': {'chunk_index': 1,
                           'snapshot': {'q': np.zeros(6),
                                        'object_pos':
                                            np.array(task['block_pos'],
                                                     dtype=float),
                                        'steps': 50},
                           'env_step': 50, 'dist': 0.2},
             'result': {'steps': 210, 'object_pos': [0.1, 0.2, 0.02],
                        'placed_distance_m': 0.01, 'approach_steps': 30},
             'frames': [(np.zeros(20), np.zeros(6))] * 160,
             'grasped': True}
    entry = ce.episode_entry(task, trial)
    assert entry['source'] == 'early_branch'
    assert entry['steps'] == 160
    assert entry['branch'] == {'chunk_index': 1, 'env_step': 50,
                               'dist_m': 0.2}
    assert entry['handover']['env_step'] == 50
    assert entry['close_start_frame'] == 30


def test_reached_stop():
    summary = ce.new_summary()
    assert ce.reached_stop(summary, 300, 600) is None
    summary['recorded_episodes'] = 300
    assert ce.reached_stop(summary, 300, 600) == 'target_reached'
    summary['recorded_episodes'] = 0
    summary['tried_tasks'] = 600
    assert ce.reached_stop(summary, 300, 600) == 'task_cap'
