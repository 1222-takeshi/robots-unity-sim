"""分岐ロールアウト収集（collect_branches）の単体テスト。

torch / lerobot は読まない（CI の pytest 環境に無いため）。方策は
決め打ちの行動列を返す代役に置き換える。
"""

import numpy as np
import pytest

from so101_rl_env import collect_branches as cb
from so101_rl_env.collect_corrections import restore_env, state_of
from so101_rl_env.env import JOINT_NAMES, MAX_STEP_RAD
from so101_rl_env.kinematics import load_chain
from so101_rl_env.pickplace import (GRASP_TOL_M, GRIPPER_CLOSED_THRESH,
                                    PickPlaceEnv, generate_tasks)
from so101_rl_env.teacher import dls_action
from so101_rl_env.urdf import default_urdf_path

GRIPPER = JOINT_NAMES.index('gripper')


@pytest.fixture(scope='module')
def tasks():
    chain = load_chain(default_urdf_path())
    return generate_tasks(chain, seed=0, count=3)[0]


def _close_action():
    action = np.zeros(len(JOINT_NAMES))
    action[GRIPPER] = MAX_STEP_RAD
    return action


def _record(index, dist=0.5, dz=0.05, gripper=0.0, early=False,
            eligible=True):
    return {'chunk_index': index,
            'snapshot': {'q': np.zeros(6), 'object_pos': np.zeros(3),
                         'steps': index * 50},
            'env_step': index * 50, 'gripper': gripper, 'dist': dist,
            'dz': dz, 'early_close': early,
            'event_offset': 3 if early else None,
            'event_dist': 0.1 if early else None,
            'base_eligible': eligible}


def _summarize(candidates):
    return [(c['chunk_index'], c['rank'], c['primary'], c['types'])
            for c in candidates]


# -- classify_candidates ------------------------------------------------------

def test_candidates_are_ordered_by_priority():
    records = [_record(0, dist=0.12, dz=0.05),     # far（その他）
               _record(1, dist=0.05),              # band
               _record(2, dist=0.10, dz=-0.01),    # far（dz 負）
               _record(3, early=True)]             # close
    assert _summarize(cb.classify_candidates(records)) == [
        (3, 0, 'branch_close', ['branch_close']),
        (2, 1, 'branch_far', ['branch_far']),
        (1, 2, 'branch_band', ['branch_band']),
        (0, 3, 'branch_far', ['branch_far'])]


def test_close_and_band_only_on_first_chunk():
    records = [_record(0, dist=0.05), _record(1, dist=0.05),
               _record(2, early=True), _record(3, early=True)]
    assert _summarize(cb.classify_candidates(records)) == [
        (2, 0, 'branch_close', ['branch_close']),
        (0, 2, 'branch_band', ['branch_band'])]


def test_first_is_judged_among_eligible_chunks():
    records = [_record(0, dist=0.05, gripper=0.5),
               _record(1, early=True, eligible=False),
               _record(2, dist=0.05),
               _record(3, early=True)]
    assert [(c['chunk_index'], c['primary'])
            for c in cb.classify_candidates(records)] == [
        (3, 'branch_close'), (2, 'branch_band')]


def test_far_is_kept_for_every_matching_chunk():
    records = [_record(1, dist=0.10), _record(0, dist=0.12)]
    assert [c['chunk_index']
            for c in cb.classify_candidates(records)] == [0, 1]


def test_state_with_several_types_is_one_candidate():
    records = [_record(0, dist=0.05, early=True),
               _record(1, dist=0.10, dz=-0.02, early=True)]
    assert _summarize(cb.classify_candidates(records)) == [
        (0, 0, 'branch_close', ['branch_close', 'branch_band']),
        (1, 1, 'branch_far', ['branch_far'])]


def test_negative_dz_far_comes_before_band():
    records = [_record(0, dist=0.05), _record(1, dist=0.10, dz=-0.001),
               _record(2, dist=0.10, dz=0.0)]
    assert [c['chunk_index']
            for c in cb.classify_candidates(records)] == [1, 0, 2]


# -- 適格条件の境界 -----------------------------------------------------------

@pytest.mark.parametrize('dist, expected', [
    (0.03, []),
    (0.0301, ['branch_band']),
    (0.08, ['branch_band']),
    (0.0801, ['branch_far']),
    (0.15, ['branch_far']),
    (0.1501, []),
])
def test_distance_band_boundaries(dist, expected):
    assert cb.eligible_types(_record(0, dist=dist)) == expected


@pytest.mark.parametrize('gripper, expected', [
    (0.2, ['branch_close', 'branch_band']),
    (0.2001, ['branch_close']),
    (0.7999, ['branch_close']),
    (0.8, []),
])
def test_gripper_boundaries(gripper, expected):
    record = _record(0, dist=0.05, gripper=gripper, early=True)
    assert cb.eligible_types(record) == expected


def test_ineligible_state_has_no_types_and_is_counted():
    records = [_record(0, dist=0.05, early=True, eligible=False),
               _record(1, early=True, gripper=0.8),
               _record(2, early=True)]
    assert cb.eligible_types(records[0]) == []
    assert cb.count_ineligible_detections(records) == 2


def test_early_close_requires_distance_over_tolerance():
    sim = {'grasp_event': True, 'event_dist': GRASP_TOL_M}
    assert not cb.is_early_close(sim)
    sim['event_dist'] = GRASP_TOL_M + 1e-6
    assert cb.is_early_close(sim)
    assert not cb.is_early_close({'grasp_event': False, 'event_dist': None})


def test_chunk_record_base_eligibility(tasks):
    env = PickPlaceEnv()
    env.reset(tasks[0])
    assert cb.chunk_record(env, tasks[0], 0, False)['base_eligible']
    assert not cb.chunk_record(env, tasks[0], 0, True)['base_eligible']
    env.object_pos = env.object_pos + np.array([1e-12, 0.0, 0.0])
    assert not cb.chunk_record(env, tasks[0], 0, False)['base_eligible']
    for name in ('attached', 'released'):
        env.reset(tasks[0])
        setattr(env, name, True)
        assert not cb.chunk_record(env, tasks[0], 0, False)['base_eligible']


# -- simulate_planned と早閉じ ------------------------------------------------

def _snapshot_toward(task, tol_m, max_steps):
    """reset 後に対象物中心へ寄せた状態の控えと距離を作る。"""
    env = PickPlaceEnv()
    env.reset(task)
    target = np.array(task['block_pos'], dtype=float)
    for _ in range(max_steps):
        if np.linalg.norm(env.tcp() - target) <= tol_m:
            break
        env.step(dls_action(env.chain, env.q, target))
    return state_of(env), float(np.linalg.norm(env.tcp() - target))


def test_closing_far_from_object_is_early_close(tasks):
    snapshot, dist = _snapshot_toward(tasks[0], GRASP_TOL_M, 3)
    assert dist > GRASP_TOL_M
    sim = cb.simulate_planned(snapshot, tasks[0], [_close_action()] * 50)
    assert sim['grasp_event']
    assert sim['event_dist'] > GRASP_TOL_M
    assert cb.is_early_close(sim)
    # 最初の掴みイベントで止まる。
    assert sim['executed_steps'] == sim['event_offset'] + 1
    assert len(sim['trace']) == sim['executed_steps']
    assert sim['trace'][-1]['q'][GRIPPER] >= GRIPPER_CLOSED_THRESH
    assert sim['trace'][-2]['q'][GRIPPER] < GRIPPER_CLOSED_THRESH


def test_closing_near_object_is_not_early_close(tasks):
    snapshot, dist = _snapshot_toward(tasks[0], 0.015, 300)
    assert dist <= GRASP_TOL_M
    sim = cb.simulate_planned(snapshot, tasks[0], [_close_action()] * 50)
    assert sim['grasp_event']
    assert sim['event_dist'] <= GRASP_TOL_M
    assert not cb.is_early_close(sim)


def test_simulate_without_stop_runs_whole_plan(tasks):
    snapshot, _ = _snapshot_toward(tasks[0], GRASP_TOL_M, 3)
    sim = cb.simulate_planned(snapshot, tasks[0], [_close_action()] * 50,
                              stop_at_grasp=False)
    assert sim['executed_steps'] == 50
    assert sim['event_offset'] < 49


def test_snapshot_restore_round_trip(tasks):
    source = PickPlaceEnv()
    source.reset(tasks[1])
    for _ in range(7):
        source.step(np.full(6, 0.01))
    restored = PickPlaceEnv()
    restore_env(restored, tasks[1], state_of(source))
    assert cb.differing_keys(cb.env_attributes(source),
                             cb.env_attributes(restored)) == []
    for i in range(40):
        action = np.full(6, 0.03 if i % 3 else -0.02)
        obs_a = source.step(action)[0]
        obs_b = restored.step(action)[0]
        assert np.array_equal(obs_a, obs_b)
    assert cb.differing_keys(cb.env_attributes(source),
                             cb.env_attributes(restored)) == []


# -- ロールアウト（方策は代役） -----------------------------------------------

class _ScriptedRunner:
    """チャンク番号ごとの行動を返す方策の代役。"""

    def __init__(self, action_of_chunk):
        self.action_of_chunk = action_of_chunk
        self.queue = []
        self.chunks = 0

    def reset(self):
        self.queue = []
        self.chunks = 0

    def act(self, env):
        planned = None
        if not self.queue:
            self.queue = [self.action_of_chunk(self.chunks)
                          for _ in range(cb.N_ACTION_STEPS)]
            planned = list(self.queue)
            self.chunks += 1
        return self.queue.pop(0), planned


def _close_in_second_chunk(index):
    return _close_action() if index >= 1 else np.zeros(6)


def test_rollout_stops_before_early_close_chunk(tasks):
    env = PickPlaceEnv()
    run = cb.rollout(env, tasks[0], _ScriptedRunner(_close_in_second_chunk))
    assert [r['early_close'] for r in run['records']] == [False, True]
    assert env.steps == cb.N_ACTION_STEPS   # 2つ目のチャンクは実行しない
    assert env.q[GRIPPER] == 0.0


def test_acceptance_rollout_matches_replica(tasks):
    env = PickPlaceEnv()
    run = cb.rollout(env, tasks[0], _ScriptedRunner(_close_in_second_chunk),
                     acceptance=True)
    checks = run['checks']
    assert env.steps == 1500
    assert len(run['records']) == 30
    # 掴みイベントが起きた2つ目のチャンクまでを比較する。
    assert checks['compared_chunks'] == 2
    assert checks['compared_steps'] == 2 * cb.N_ACTION_STEPS
    assert checks['replica_mismatches'] == []
    assert checks['restore_mismatches'] == []
    assert not any(r['early_close'] or r['base_eligible']
                   for r in run['records'][2:])


def test_acceptance_detects_diverging_actions(tasks):
    class _Lying(_ScriptedRunner):
        def act(self, env):
            action, planned = super().act(env)
            return action + 0.01, planned

    run = cb.rollout(PickPlaceEnv(), tasks[0],
                     _Lying(lambda i: np.zeros(6)), acceptance=True)
    assert run['checks']['replica_mismatches']


def test_run_acceptance_checks_reference(tasks):
    runner = _ScriptedRunner(lambda i: np.zeros(6))
    reference = {'results': [{'success': False,
                              'block_pos': list(tasks[0]['block_pos'])}]}
    report = cb.run_acceptance(PickPlaceEnv(), runner, tasks[:1], reference)
    assert report['passed']
    assert report['replica']['compared_steps'] == 1500
    reference['results'][0]['success'] = True
    report = cb.run_acceptance(PickPlaceEnv(), runner, tasks[:1], reference)
    assert not report['passed']
    assert report['reproduction']['mismatched_indices'] == [0]


# -- 教師試行・記録・停止規則 -------------------------------------------------

def test_collect_records_replayable_teacher_episodes(tasks):
    arrays, sidecar = cb.collect(
        PickPlaceEnv(), _ScriptedRunner(_close_in_second_chunk),
        lambda seed: tasks, {cb.position_key(tasks[1]['block_pos'])},
        target_total=2, target_branch_close=2)
    summary = sidecar['summary']
    assert summary['stop_reason'] == 'target_reached'
    assert summary['tried_tasks'] == 2          # 排除した1件は数えない
    assert summary['candidate_seeds_used'] == [20261211]
    assert summary['recorded_by_type']['branch_close'] == 2
    assert summary['candidates_by_type']['branch_close'] == 2
    assert summary['tasks_with_1_record'] == 2
    assert summary['unique_task_placements'] == 2
    assert summary['teacher_env_steps'] == summary['recorded_frames']
    assert (summary['recorded_env_steps']
            == summary['recorded_frames'] + 2 * cb.N_ACTION_STEPS)

    for i, entry in enumerate(sidecar['episodes']):
        assert entry['source'] == 'branch'
        assert entry['branch_type'] == 'branch_close'
        assert entry['handover']['env_step'] == cb.N_ACTION_STEPS
        assert entry['branch']['chunk_index'] == 1
        assert entry['steps'] == len(arrays[f'ep{i}_act'])
        start = entry['close_start_frame']
        assert entry['gripper_at_close_start'] == pytest.approx(
            float(arrays[f'ep{i}_obs'][start][GRIPPER]))
        # float32 で保存した行動列を再生すると結果が厳密に一致する。
        env = PickPlaceEnv()
        handover = entry['handover']
        restore_env(env, {'block_pos': entry['block_pos'],
                          'color': entry['color']},
                    {'q': handover['q'],
                     'object_pos': handover['object_pos'],
                     'steps': handover['env_step']})
        for action in arrays[f'ep{i}_act']:
            env.step(action.astype(float))
        assert env.released and env.lift_achieved
        assert np.array_equal(env.object_pos, entry['object_pos'])


def test_collect_stops_when_pools_are_exhausted(tasks):
    arrays, sidecar = cb.collect(
        PickPlaceEnv(), _ScriptedRunner(_close_in_second_chunk),
        lambda seed: tasks[:1], set())
    summary = sidecar['summary']
    assert summary['stop_reason'] == 'pools_exhausted'
    assert summary['tried_tasks'] == 1          # 同じ配置は再利用しない
    assert len(summary['candidate_seeds_used']) == cb.MAX_SEEDS


def test_stop_rule():
    summary = cb.new_summary()
    summary['recorded_episodes'] = 600
    summary['recorded_by_type']['branch_close'] = 299
    summary['tried_tasks'] = 1499
    assert cb.reached_stop(summary, 600, 300, 1500) is None
    summary['tried_tasks'] = 1500
    assert cb.reached_stop(summary, 600, 300, 1500) == 'task_cap'
    summary['recorded_by_type']['branch_close'] = 300
    assert cb.reached_stop(summary, 600, 300, 1500) == 'target_reached'


def test_add_task_counts_failures_and_far_breakdown():
    records = [_record(0, dist=0.10, dz=-0.01), _record(1, dist=0.12)]
    candidates = cb.classify_candidates(records)
    trials = [
        {'candidate': candidates[0], 'frames': [None] * 5,
         'result': {'success': True, 'failure_stage': None, 'steps': 5}},
        {'candidate': candidates[1], 'frames': [None],
         'result': {'success': False, 'failure_stage': 'grasp',
                    'steps': 51}}]
    summary = cb.new_summary()
    cb.add_task(summary, records, candidates, trials)
    assert summary['trials_by_type']['branch_far'] == 2
    assert summary['recorded_frames_by_type']['branch_far'] == 5
    assert summary['teacher_failure_breakdown'] == {'grasp': 1}
    far = summary['branch_far_breakdown']
    assert far['negative/0.08_0.11'] == {
        'candidates': 1, 'trials': 1, 'recorded': 1}
    assert far['nonnegative/0.11_0.15'] == {
        'candidates': 1, 'trials': 1, 'recorded': 0}
