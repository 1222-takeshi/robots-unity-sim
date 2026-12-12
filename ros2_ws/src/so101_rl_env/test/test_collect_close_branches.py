"""閉じ領域の分岐補正収集（collect_close_branches）の単体テスト。

torch / lerobot は読まない（CI の pytest 環境に無いため）。方策は
ゼロ行動を返す代役に置き換える。候補の分類はチャンク記録の
辞書を直接作って確かめる。
"""

import numpy as np

from so101_rl_env import collect_close_branches as cc
from so101_rl_env.env import JOINT_NAMES
from so101_rl_env.kinematics import load_chain
from so101_rl_env.pickplace import PickPlaceEnv, generate_tasks
from so101_rl_env.urdf import default_urdf_path


def _record(chunk_index, dist, early_close=False, gripper=0.0,
            base_eligible=True, dz=0.0):
    return {'chunk_index': chunk_index,
            'snapshot': {'q': np.zeros(6),
                         'object_pos': np.zeros(3),
                         'steps': chunk_index * 50},
            'env_step': chunk_index * 50,
            'gripper': gripper,
            'dist': dist,
            'dz': dz,
            'early_close': early_close,
            'event_offset': 10 if early_close else None,
            'event_dist': dist if early_close else None,
            'base_eligible': base_eligible}


def test_classify_close_and_zone_are_separate_candidates():
    records = [_record(0, 0.30),
               _record(1, 0.12, early_close=True),
               _record(2, 0.07),
               _record(3, 0.05)]
    candidates = cc.classify_close_candidates(records)
    assert [c['primary'] for c in candidates] == ['branch_close',
                                                  'branch_zone']
    assert candidates[0]['chunk_index'] == 1
    assert candidates[0]['types'] == ['branch_close']
    assert candidates[1]['chunk_index'] == 2
    assert candidates[1]['types'] == ['branch_zone']


def test_classify_same_chunk_merges_into_branch_close():
    records = [_record(0, 0.30),
               _record(1, 0.06, early_close=True)]
    candidates = cc.classify_close_candidates(records)
    assert len(candidates) == 1
    assert candidates[0]['primary'] == 'branch_close'
    assert candidates[0]['types'] == ['branch_close', 'branch_zone']


def test_classify_zone_only():
    records = [_record(0, 0.30), _record(1, 0.09), _record(2, 0.08)]
    candidates = cc.classify_close_candidates(records)
    assert len(candidates) == 1
    assert candidates[0]['primary'] == 'branch_zone'
    assert candidates[0]['chunk_index'] == 2


def test_classify_skips_ineligible_and_closed_gripper():
    records = [_record(0, 0.05, base_eligible=False),
               _record(1, 0.12, early_close=True, gripper=0.9),
               _record(2, 0.20)]
    # 不適格なチャンクは zone の「初めて」を消費しない。
    assert cc.classify_close_candidates(records) == []
    records[0]['base_eligible'] = True
    candidates = cc.classify_close_candidates(records)
    assert [c['primary'] for c in candidates] == ['branch_zone']
    assert candidates[0]['chunk_index'] == 0


def test_classify_only_first_branch_close():
    records = [_record(0, 0.20, early_close=True),
               _record(1, 0.15, early_close=True),
               _record(2, 0.05)]
    candidates = cc.classify_close_candidates(records)
    closes = [c for c in candidates if c['primary'] == 'branch_close']
    assert len(closes) == 1
    assert closes[0]['chunk_index'] == 0


def test_reached_stop_requires_branch_close_quota():
    summary = cc.new_summary()
    assert cc.reached_stop(summary, 300, 150, 900) is None
    summary['recorded_episodes'] = 300
    assert cc.reached_stop(summary, 300, 150, 900) is None
    summary['recorded_by_type']['branch_close'] = 150
    assert cc.reached_stop(summary, 300, 150, 900) == 'target_reached'
    summary = cc.new_summary()
    summary['tried_tasks'] = 900
    assert cc.reached_stop(summary, 300, 150, 900) == 'task_cap'


def test_episode_entry_fields():
    task = {'color': 'red', 'block_pos': [0.2, 0.1, 0.01]}
    candidate = _record(3, 0.06, early_close=True)
    trial = {'candidate': dict(candidate, primary='branch_close',
                               types=['branch_close', 'branch_zone']),
             'result': {'steps': 260, 'object_pos': [0.1, 0.2, 0.02],
                        'placed_distance_m': 0.01, 'approach_steps': 40,
                        'reached_tol': True},
             'frames': [(np.zeros(20), np.zeros(6))] * 110,
             'grasped': True}
    entry = cc.episode_entry(task, trial)
    assert entry['source'] == 'close_branch'
    assert entry['branch_type'] == 'branch_close'
    assert entry['branch_types'] == ['branch_close', 'branch_zone']
    assert entry['steps'] == 110
    assert entry['branch']['chunk_index'] == 3
    assert entry['branch']['dist_m'] == 0.06
    assert entry['branch']['early_close_event_offset'] == 10
    assert entry['handover']['env_step'] == 150
    assert entry['close_start_frame'] == 40


class ChunkRunner:
    """50 ステップごとに実行予定列を返す代役（ゼロ行動）。"""

    def reset(self):
        pass

    def act(self, env):
        action = np.zeros(len(JOINT_NAMES))
        if env.steps % 50 == 0:
            return action, [action] * 50
        return action, None


def _task():
    chain = load_chain(default_urdf_path())
    return generate_tasks(chain, seed=0, count=1)[0][0]


def test_rollout_records_cover_all_chunks_without_candidates():
    env = PickPlaceEnv()
    records = cc.rollout_records(env, _task(), ChunkRunner())
    assert len(records) >= 2
    assert [r['chunk_index'] for r in records] == list(
        range(len(records)))
    # ゼロ行動では閉じも接近も起きないため候補は無い。
    assert cc.classify_close_candidates(records) == []
