"""分岐ロールアウト型の DAgger データ収集（lerobot 専用 venv）。

使い方（ACT の推論が要るため lerobot 専用 venv で実行する）:
  # 収集前の受入確認（データは保存しない）
  PYTHONPATH=ros2_ws/src/so101_rl_env \\
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_branches \\
      --acceptance --acceptance-out <受入確認の結果 JSON>

  # 収集
  PYTHONPATH=ros2_ws/src/so101_rl_env \\
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_branches \\
      --exclusion ~/so101_il_datasets/\\
exclusion_eval_plus_v1_v2_v3_v4_v5.json \\
      --out ~/so101_il_datasets/pick_place_sim_v6_branches_staging \\
      --base-staging ~/so101_il_datasets/pick_place_sim_v5_staging \\
      --merged-out ~/so101_il_datasets/pick_place_sim_v6_staging

設計（事前登録記録（ミラーには含めない） の第9ラウンド段階Bの事前登録
どおり）:

- 凍結した第8ラウンドの ACT 方策を新しい配置で実行し、チャンク
  推論時刻の状態（分岐点）から決め打ちの教師（Teacher.takeover）
  を実行する。記録するのは教師が成功した軌道だけで、方策の実行
  区間は記録しない。
- 早閉じは、チャンク開始時の状態を使い捨ての環境へ復元し、
  実行予定列（そのチャンクで環境へ渡る行動）を流して検出する。
- 分岐種別は branch_close / branch_far / branch_band。1タスク
  あたり優先順位の高い順に最大 --max-trials-per-task 件まで教師
  試行を行う。
- 出力は collect_demos.py と同じ中間形式（episodes.npz ＋
  collection_summary.json）。

集計の数え方:

- recorded_env_steps は記録したエピソードの result['steps']
  （分岐までのステップを含む）の合計、teacher_env_steps は
  そこから分岐ステップを引いた（教師が消費した）合計。
- candidates_by_type と branch_far_breakdown は、その種別を
  含む候補状態を数える（主ラベルが別の状態も含む）。
  trials_by_type / recorded_by_type / recorded_frames_by_type は
  主ラベルで数える。

torch / lerobot は main() の中で読み込む（モジュールの import
だけでは引かない）。
"""

import argparse
import json
import os

import numpy as np

from .act_common import judge_rollout, policy_observation, renamed_stats
from .collect_corrections import (merge_staging, restore_env, state_of,
                                  takeover_from, write_staging)
from .env import JOINT_NAMES
from .pickplace import (GRASP_TOL_M, GRIPPER_CLOSED_THRESH,
                        GRIPPER_OPEN_THRESH, PickPlaceEnv, generate_tasks,
                        tasks_from_jsonable)

N_ACTION_STEPS = 50          # 事前登録の実行条件（チャンクの実行長）
BAND_MAX_M = 0.08            # branch_band の上限＝branch_far の下限
FAR_SPLIT_M = 0.11           # branch_far の内訳の距離帯の境目
FAR_MAX_M = 0.15             # branch_far の上限
TYPES = ('branch_close', 'branch_far', 'branch_band')
FAR_SIGNS = ('negative', 'nonnegative')
FAR_BANDS = ('0.08_0.11', '0.11_0.15')
MAX_SEEDS = 6                # 配置候補の種は開始から最大6個
_GRIPPER_IDX = JOINT_NAMES.index('gripper')
# 優先順位（rank）ごとの主ラベル。
_PRIMARY_BY_RANK = ('branch_close', 'branch_far', 'branch_band',
                    'branch_far')


# -- 環境状態と複製シミュレーション ------------------------------------------

def env_attributes(env):
    """環境の全属性の控え（復元の完全性の確認に使う）。"""
    return {'q': np.array(env.q, dtype=float),
            'object_pos': np.array(env.object_pos, dtype=float),
            'color': env.color,
            'attached': bool(env.attached),
            'grasp_offset': np.array(env.grasp_offset, dtype=float),
            'steps': int(env.steps),
            'lift_streak': int(env.lift_streak),
            'lift_achieved': bool(env.lift_achieved),
            'released': bool(env.released)}


def differing_keys(a, b):
    """2つの控え（同じキーの辞書）で完全一致しないキーの列。"""
    return [k for k in a if not np.array_equal(a[k], b[k])]


def assert_pre_grasp(attrs):
    """掴み前（restore_env の既定値で状態が決まる）ことを確認する。"""
    assert not attrs['attached']
    assert not np.any(attrs['grasp_offset'])
    assert attrs['lift_streak'] == 0
    assert not attrs['lift_achieved']
    assert not attrs['released']


def step_record(env, obs, terminated, truncated, info):
    """1ステップ後の観測・内部状態・イベント・終了フラグの控え。"""
    record = env_attributes(env)
    record.update({'obs': np.array(obs, dtype=float),
                   'grasp_event': bool(info['grasp_event']),
                   'release_event': bool(info['release_event']),
                   'terminated': bool(terminated),
                   'truncated': bool(truncated)})
    return record


def simulate_planned(snapshot, task, planned_actions, urdf_path=None,
                     stop_at_grasp=True):
    """snapshot を復元した複製環境に実行予定列を流す。

    stop_at_grasp のときは最初の grasp_event のステップで止める。
    terminated / truncated でも止める。戻り値の event_offset は
    最初の grasp_event の列内位置（0 始まり）、event_dist はその
    ステップ後の手先―対象物距離。initial は復元直後の全属性。
    """
    env = PickPlaceEnv(urdf_path)
    restore_env(env, task, snapshot)
    initial = env_attributes(env)
    trace = []
    event_offset = None
    event_dist = None
    for i, action in enumerate(planned_actions):
        obs, terminated, truncated, info = env.step(
            np.asarray(action, dtype=float))
        trace.append(step_record(env, obs, terminated, truncated, info))
        if info['grasp_event'] and event_offset is None:
            event_offset = i
            event_dist = float(np.linalg.norm(
                info['tcp'] - info['object_pos']))
            if stop_at_grasp:
                break
        if terminated or truncated:
            break
    return {'grasp_event': event_offset is not None,
            'event_offset': event_offset,
            'event_dist': event_dist,
            'trace': trace,
            'executed_steps': len(trace),
            'initial': initial}


def is_early_close(sim):
    """掴みイベントが起き、その距離が許容を超えていれば早閉じ。"""
    return bool(sim['grasp_event'] and sim['event_dist'] > GRASP_TOL_M)


# -- チャンク記録と候補の分類 ------------------------------------------------

def chunk_record(env, task, chunk_index, grasp_event_seen, sim=None):
    """推論時刻の状態（チャンク実行前）のチャンク記録を作る。

    sim は simulate_planned の戻り値。掴みイベントが実ロール
    アウトで既に起きた後は None を渡す（早閉じは False）。
    """
    snapshot = state_of(env)
    tcp = env.tcp()
    early = sim is not None and is_early_close(sim)
    base_eligible = (
        not grasp_event_seen
        and not env.attached
        and np.array_equal(env.object_pos,
                           np.asarray(task['block_pos'], dtype=float))
        and not env.released)
    return {'chunk_index': int(chunk_index),
            'snapshot': snapshot,
            'env_step': snapshot['steps'],
            'gripper': float(env.q[_GRIPPER_IDX]),
            'dist': float(np.linalg.norm(tcp - env.object_pos)),
            'dz': float(tcp[2] - env.object_pos[2]),
            'early_close': bool(early),
            'event_offset': sim['event_offset'] if early else None,
            'event_dist': sim['event_dist'] if early else None,
            'base_eligible': bool(base_eligible)}


def eligible_types(record):
    """チャンク開始状態が適格条件を満たす分岐種別の列。

    「最初の1件だけ」の制限は classify_candidates が掛ける。
    """
    if not record['base_eligible']:
        return []
    types = []
    if record['early_close'] and record['gripper'] < GRIPPER_CLOSED_THRESH:
        types.append('branch_close')
    if record['gripper'] <= GRIPPER_OPEN_THRESH:
        if BAND_MAX_M < record['dist'] <= FAR_MAX_M:
            types.append('branch_far')
        if GRASP_TOL_M < record['dist'] <= BAND_MAX_M:
            types.append('branch_band')
    return types


def candidate_rank(types, dz):
    """優先順位（小さいほど先に試す）。"""
    if 'branch_close' in types:
        return 0
    if 'branch_far' in types and dz < 0:
        return 1
    if 'branch_band' in types:
        return 2
    return 3


def classify_candidates(records):
    """チャンク記録列から、(rank, chunk_index) 順の候補列を作る。

    branch_close と branch_band は最初の該当チャンクだけに付け、
    branch_far は該当する全チャンクに付ける。
    """
    once = {'branch_close', 'branch_band'}
    used = set()
    candidates = []
    for record in sorted(records, key=lambda r: r['chunk_index']):
        types = [t for t in eligible_types(record) if t not in used]
        used.update(once.intersection(types))
        if not types:
            continue
        rank = candidate_rank(types, record['dz'])
        candidates.append(dict(record, types=types, rank=rank,
                               primary=_PRIMARY_BY_RANK[rank]))
    return sorted(candidates,
                  key=lambda c: (c['rank'], c['chunk_index']))


def count_ineligible_detections(records):
    """早閉じを検出したが branch_close に適格でないチャンクの数。"""
    return sum(1 for r in records
               if r['early_close']
               and 'branch_close' not in eligible_types(r))


# -- ロールアウト ------------------------------------------------------------

def rollout(env, task, runner, urdf_path=None, acceptance=False):
    """方策を1タスク実行し、チャンク記録などを返す。

    runner は reset() と act(env) を持つ。act は (行動, 予定列) を
    返し、予定列は推論時刻だけ [戻り値] + 残りキューの行動列、
    それ以外は None。

    収集モードでは、適格な branch_close のチャンクが現れたら、
    そのチャンクを実行せずに終える。受入確認モード
    （acceptance=True）では最後まで実行し、掴み前の全チャンクで
    複製シミュレーションと実ロールアウトを突き合わせる。
    """
    env.reset(task)
    runner.reset()
    records = []
    checks = {'compared_chunks': 0, 'compared_steps': 0,
              'replica_mismatches': [], 'restore_mismatches': []}
    grasp_event_seen = False
    ever_attached = False
    replica = None   # 突き合わせ中の (チャンク番号, 複製側の trace)
    offset = 0
    while True:
        inference = env.steps % N_ACTION_STEPS == 0
        action, planned = runner.act(env)
        # 行動キューが空になる時刻と 50 の倍数の一致を確認する。
        assert (planned is not None) == inference, (
            f'推論時刻がずれています: env.steps={env.steps}')
        if inference:
            assert len(planned) == N_ACTION_STEPS
            chunk_index = len(records)
            sim = None
            if not grasp_event_seen:
                attrs = env_attributes(env)
                assert_pre_grasp(attrs)
                sim = simulate_planned(
                    state_of(env), task, planned, urdf_path,
                    stop_at_grasp=not acceptance)
            record = chunk_record(env, task, chunk_index,
                                  grasp_event_seen, sim)
            records.append(record)
            if (not acceptance
                    and 'branch_close' in eligible_types(record)):
                break
            replica = None
            offset = 0
            if acceptance and sim is not None:
                replica = (chunk_index, sim['trace'])
                checks['compared_chunks'] += 1
                keys = differing_keys(attrs, sim['initial'])
                if keys:
                    checks['restore_mismatches'].append(
                        {'chunk_index': chunk_index, 'keys': keys})
        obs, terminated, truncated, info = env.step(action)
        if replica is not None:
            chunk_index, trace = replica
            real = step_record(env, obs, terminated, truncated, info)
            keys = (differing_keys(real, trace[offset])
                    if offset < len(trace) else ['missing_step'])
            checks['compared_steps'] += 1
            if keys:
                checks['replica_mismatches'].append(
                    {'chunk_index': chunk_index, 'offset': offset,
                     'keys': keys})
            offset += 1
        grasp_event_seen = grasp_event_seen or bool(info['grasp_event'])
        ever_attached = ever_attached or bool(info['attached'])
        if terminated or truncated:
            break
    return {'records': records, 'ever_attached': ever_attached,
            'checks': checks}


# -- 教師試行と記録 ----------------------------------------------------------

def run_trial(task, candidate, urdf_path=None):
    """分岐状態から教師を実行し、試行の辞書を返す。"""
    rec_env, result = takeover_from(task, candidate['snapshot'], urdf_path)
    return {'candidate': candidate, 'result': result,
            'frames': list(rec_env.frames)}


def gripper_at_close_start(frames, approach_steps):
    """閉じ段階の最初のフレームの観測のグリッパ値（無ければ None）。"""
    if approach_steps >= len(frames):
        return None
    return float(frames[approach_steps][0][_GRIPPER_IDX])


def episode_entry(task, trial):
    """成功した試行の sidecar 項目。"""
    result = trial['result']
    candidate = trial['candidate']
    snapshot = candidate['snapshot']
    q = [float(v) for v in snapshot['q']]
    object_pos = [float(v) for v in snapshot['object_pos']]
    env_step = int(snapshot['steps'])
    return {'color': task['color'],
            'block_pos': [float(v) for v in task['block_pos']],
            'steps': len(trial['frames']),
            'env_steps': result['steps'],
            'object_pos': result['object_pos'],
            'placed_distance_m': result['placed_distance_m'],
            'approach_plan': None,
            'source': 'branch',
            'branch_type': candidate['primary'],
            'branch_types': list(candidate['types']),
            # verify_dataset.py が再生の起点に使う。
            'handover': {'q': q, 'object_pos': object_pos,
                         'env_step': env_step},
            'branch': {'q': list(q), 'object_pos': list(object_pos),
                       'env_step': env_step,
                       'chunk_index': candidate['chunk_index'],
                       'dist_m': candidate['dist'],
                       'dz_m': candidate['dz'],
                       'gripper': candidate['gripper'],
                       'early_close_event_offset':
                           candidate['event_offset'],
                       'early_close_event_dist_m':
                           candidate['event_dist']},
            'close_start_frame': result['approach_steps'],
            'gripper_at_branch': float(snapshot['q'][_GRIPPER_IDX]),
            'gripper_at_close_start': gripper_at_close_start(
                trial['frames'], result['approach_steps']),
            'reached_tol': result['reached_tol']}


# -- 集計 --------------------------------------------------------------------

def far_key(dist, dz):
    """branch_far の内訳のキー（dz の符号 / 距離帯）。"""
    sign = FAR_SIGNS[0] if dz < 0 else FAR_SIGNS[1]
    band = FAR_BANDS[0] if dist <= FAR_SPLIT_M else FAR_BANDS[1]
    return f'{sign}/{band}'


def new_summary():
    return {'tried_tasks': 0,
            'recorded_episodes': 0,
            'recorded_frames': 0,
            'recorded_env_steps': 0,
            'teacher_env_steps': 0,
            'candidates_by_type': {t: 0 for t in TYPES},
            'trials_by_type': {t: 0 for t in TYPES},
            'recorded_by_type': {t: 0 for t in TYPES},
            'recorded_frames_by_type': {t: 0 for t in TYPES},
            'detected_ineligible_chunks': 0,
            'teacher_failure_breakdown': {},
            'unique_task_placements': 0,
            'tasks_with_1_record': 0,
            'tasks_with_2_records': 0,
            'branch_far_breakdown': {
                f'{s}/{b}': {'candidates': 0, 'trials': 0, 'recorded': 0}
                for s in FAR_SIGNS for b in FAR_BANDS},
            'candidate_seeds_used': [],
            'stop_reason': None}


def add_task(summary, records, candidates, trials):
    """1タスクぶん（候補と教師試行の結果）を集計に足す。

    タスク配置は収集内で重複しないため、記録のあったタスク数が
    そのままユニークな配置数になる。
    """
    summary['tried_tasks'] += 1
    summary['detected_ineligible_chunks'] += count_ineligible_detections(
        records)
    far = summary['branch_far_breakdown']
    for c in candidates:
        for t in c['types']:
            summary['candidates_by_type'][t] += 1
        if 'branch_far' in c['types']:
            far[far_key(c['dist'], c['dz'])]['candidates'] += 1

    n_recorded = 0
    for trial in trials:
        c = trial['candidate']
        result = trial['result']
        primary = c['primary']
        cell = (far[far_key(c['dist'], c['dz'])]
                if 'branch_far' in c['types'] else None)
        summary['trials_by_type'][primary] += 1
        if cell is not None:
            cell['trials'] += 1
        if not result['success']:
            breakdown = summary['teacher_failure_breakdown']
            stage = result['failure_stage']
            breakdown[stage] = breakdown.get(stage, 0) + 1
            continue
        n_recorded += 1
        n_frames = len(trial['frames'])
        summary['recorded_episodes'] += 1
        summary['recorded_frames'] += n_frames
        summary['recorded_env_steps'] += result['steps']
        summary['teacher_env_steps'] += (result['steps']
                                         - c['snapshot']['steps'])
        summary['recorded_by_type'][primary] += 1
        summary['recorded_frames_by_type'][primary] += n_frames
        if cell is not None:
            cell['recorded'] += 1

    if n_recorded:
        summary['unique_task_placements'] += 1
    if n_recorded in (1, 2):
        summary[('tasks_with_1_record' if n_recorded == 1
                 else 'tasks_with_2_records')] += 1


# -- 収集 --------------------------------------------------------------------

def position_key(block_pos):
    """配置の一致判定のキー（小数9桁に丸めた位置）。"""
    return tuple(float(v) for v in np.round(block_pos, 9))


def reached_stop(summary, target_total, target_branch_close, task_cap):
    """停止規則。止める理由を返す（続けるなら None）。"""
    if (summary['recorded_episodes'] >= target_total
            and summary['recorded_by_type']['branch_close']
            >= target_branch_close):
        return 'target_reached'
    if summary['tried_tasks'] >= task_cap:
        return 'task_cap'
    return None


def collect(env, runner, make_pool, excluded, seed_start=20261211,
            target_total=600, target_branch_close=300, task_cap=1500,
            max_trials_per_task=2, urdf_path=None):
    """停止規則まで収集し、(配列の辞書, sidecar) を返す。

    make_pool(seed) は配置候補のタスク列を返す。excluded は
    position_key の集合で、一致する候補はロールアウトしない。
    """
    arrays = {}
    entries = []
    summary = new_summary()
    used = set()
    reason = reached_stop(summary, target_total, target_branch_close,
                          task_cap)
    for seed in range(seed_start, seed_start + MAX_SEEDS):
        if reason is not None:
            break
        summary['candidate_seeds_used'].append(seed)
        for task in make_pool(seed):
            key = position_key(task['block_pos'])
            if key in excluded or key in used:
                continue
            used.add(key)
            records = rollout(env, task, runner, urdf_path)['records']
            candidates = classify_candidates(records)
            trials = [run_trial(task, c, urdf_path)
                      for c in candidates[:max_trials_per_task]]
            add_task(summary, records, candidates, trials)
            for trial in trials:
                if not trial['result']['success']:
                    continue
                i = len(entries)
                arrays[f'ep{i}_obs'] = np.stack(
                    [o for o, _ in trial['frames']]).astype(np.float32)
                arrays[f'ep{i}_act'] = np.stack(
                    [a for _, a in trial['frames']]).astype(np.float32)
                entries.append(episode_entry(task, trial))
            if summary['tried_tasks'] % 20 == 0:
                by_type = summary['recorded_by_type']
                print(f'tried={summary["tried_tasks"]} '
                      f'success_cum={len(entries)} '
                      f'branch_close_cum={by_type["branch_close"]}',
                      flush=True)
            reason = reached_stop(summary, target_total,
                                  target_branch_close, task_cap)
            if reason is not None:
                break
        print(f'pool seed={seed}: tried_cum={summary["tried_tasks"]} '
              f'success_cum={len(entries)}', flush=True)
    summary['stop_reason'] = reason or 'pools_exhausted'
    # merge_staging / 従来の集計と同じキーも持たせる。
    summary['successes_recorded'] = len(entries)
    return arrays, {'summary': summary, 'episodes': entries}


# -- 受入確認 ----------------------------------------------------------------

def run_acceptance(env, runner, tasks, reference, urdf_path=None):
    """固定評価タスク集で受入確認を行う（データは保存しない）。

    reference は eval_act.py の出力（summary と results）。
    戻り値の passed は (a)(b)(c) がすべて満たされたときだけ True。
    """
    expected = reference['results']
    outcomes = []
    mismatched = []
    compared_chunks = 0
    compared_steps = 0
    replica_mismatches = []
    restore_mismatches = []
    for i, task in enumerate(tasks):
        run = rollout(env, task, runner, urdf_path, acceptance=True)
        judged = judge_rollout(env, task, run['ever_attached'])
        outcomes.append({'index': i, 'success': judged['success'],
                         'failure_stage': judged['failure_stage'],
                         'steps': judged['steps']})
        if (i >= len(expected)
                or judged['success'] != expected[i]['success']
                or position_key(task['block_pos'])
                != position_key(expected[i]['block_pos'])):
            mismatched.append(i)
        checks = run['checks']
        compared_chunks += checks['compared_chunks']
        compared_steps += checks['compared_steps']
        replica_mismatches += [dict(m, task_index=i)
                               for m in checks['replica_mismatches']]
        restore_mismatches += [dict(m, task_index=i)
                               for m in checks['restore_mismatches']]
        print(f'acceptance task={i} success={judged["success"]} '
              f'chunks={checks["compared_chunks"]}', flush=True)
    successes = sum(1 for o in outcomes if o['success'])
    expected_successes = sum(1 for r in expected if r['success'])
    reproduction_ok = (len(tasks) == len(expected)
                       and not mismatched
                       and successes == expected_successes)
    replica_ok = compared_chunks > 0 and not replica_mismatches
    restore_ok = compared_chunks > 0 and not restore_mismatches
    return {
        'passed': bool(reproduction_ok and replica_ok and restore_ok),
        'reproduction': {'ok': bool(reproduction_ok),
                         'episodes': len(tasks),
                         'reference_episodes': len(expected),
                         'successes': successes,
                         'reference_successes': expected_successes,
                         'mismatched_indices': mismatched},
        'replica': {'ok': bool(replica_ok),
                    'compared_chunks': compared_chunks,
                    'compared_steps': compared_steps,
                    'mismatches': replica_mismatches},
        'restore': {'ok': bool(restore_ok),
                    'compared_chunks': compared_chunks,
                    'mismatches': restore_mismatches},
        'results': outcomes}


# -- 方策の実行 --------------------------------------------------------------

class ActRunner:
    """ACT 方策を eval_act.py と同じ数値経路で1ステップずつ動かす。"""

    def __init__(self, policy, preprocessor, postprocessor, to_batch):
        assert policy.config.temporal_ensemble_coeff is None
        assert policy.config.n_action_steps == N_ACTION_STEPS
        self.policy = policy
        self.preprocessor = preprocessor
        self.postprocessor = postprocessor
        self.to_batch = to_batch   # numpy の観測 → バッチ次元付きテンソル

    def _to_env_action(self, action):
        action = self.postprocessor(action)
        return action.squeeze(0).cpu().numpy().astype(float)

    def reset(self):
        self.policy.reset()
        assert len(self.policy._action_queue) == 0

    def act(self, env):
        """(今回の行動, 推論時刻なら実行予定列／それ以外は None)。"""
        inference = len(self.policy._action_queue) == 0
        batch = self.preprocessor(self.to_batch(policy_observation(env)))
        action = self._to_env_action(self.policy.select_action(batch))
        if not inference:
            return action, None
        # キューは複写して読むだけ（余分な select_action は呼ばない）。
        rest = [self._to_env_action(a)
                for a in list(self.policy._action_queue)]
        return action, [action] + rest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint',
                        default=os.path.expanduser(
                            '~/so101_il_runs/act_pickplace_v8/'
                            'checkpoints/step-062000'),
                        help='実行する ACT 方策のチェックポイント')
    parser.add_argument('--dataset-root',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v5'),
                        help='正規化の統計を取るデータセット')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v5')
    parser.add_argument('--exclusion', default=None,
                        help='排除照合に使うタスク集 JSON（収集で必須）')
    parser.add_argument('--out', default=None,
                        help='分岐データのステージング先（収集で必須）')
    parser.add_argument('--seed-start', type=int, default=20261211)
    parser.add_argument('--pool-per-seed', type=int, default=1000)
    parser.add_argument('--target-total', type=int, default=600)
    parser.add_argument('--target-branch-close', type=int, default=300)
    parser.add_argument('--task-cap', type=int, default=1500)
    parser.add_argument('--max-trials-per-task', type=int, default=2)
    parser.add_argument('--n-action-steps', type=int,
                        default=N_ACTION_STEPS)
    parser.add_argument('--base-staging', default=None,
                        help='結合する元のステージング')
    parser.add_argument('--merged-out', default=None,
                        help='結合したステージングの出力先')
    parser.add_argument('--urdf', default=None)
    parser.add_argument('--acceptance', action='store_true',
                        help='受入確認モード（データは保存しない）')
    parser.add_argument('--acceptance-out', default=None,
                        help='受入確認の結果 JSON の出力先')
    parser.add_argument('--eval-tasks',
                        default=os.path.join(
                            os.path.expanduser('~/so101_il_datasets'),
                            'eval_tasks_seed20261128.json'))
    parser.add_argument('--eval-reference',
                        default=os.path.expanduser(
                            '~/so101_il_runs/act_pickplace_v8/'
                            'eval_final.json'))
    args = parser.parse_args(argv)

    # 指定の誤りは、長い実行を始める前に止める。
    if args.n_action_steps != N_ACTION_STEPS:
        parser.error(f'--n-action-steps は事前登録の {N_ACTION_STEPS} のみ')
    if args.acceptance:
        if args.acceptance_out is None:
            parser.error('--acceptance には --acceptance-out が必要')
    else:
        if args.exclusion is None or args.out is None:
            parser.error('収集には --exclusion と --out が必要')
        if (args.base_staging is None) != (args.merged_out is None):
            parser.error('--base-staging と --merged-out は両方指定する')
        if args.base_staging is not None:
            for name in ('episodes.npz', 'collection_summary.json'):
                if not os.path.isfile(os.path.join(args.base_staging, name)):
                    parser.error(f'--base-staging に {name} がありません')
            if os.path.realpath(args.merged_out) in (
                    os.path.realpath(args.base_staging),
                    os.path.realpath(args.out)):
                parser.error('--merged-out は別のディレクトリにする')

    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.act.processor_act import \
        make_act_pre_post_processors

    base_ds = LeRobotDataset(args.dataset_repo_id, root=args.dataset_root)
    stats = renamed_stats(base_ds)
    policy = ACTPolicy.from_pretrained(args.checkpoint)
    policy.config.n_action_steps = args.n_action_steps
    policy.eval()
    preprocessor, postprocessor = make_act_pre_post_processors(
        policy.config, dataset_stats=stats)

    def to_batch(obs):
        return {k: torch.from_numpy(v).unsqueeze(0) for k, v in obs.items()}

    runner = ActRunner(policy, preprocessor, postprocessor, to_batch)
    env = PickPlaceEnv(args.urdf)

    if args.acceptance:
        with open(args.eval_tasks) as f:
            tasks = tasks_from_jsonable(json.load(f)['tasks'])
        with open(args.eval_reference) as f:
            reference = json.load(f)
        report = run_acceptance(env, runner, tasks, reference, args.urdf)
        report['checkpoint'] = args.checkpoint
        report['dataset_root'] = args.dataset_root
        report['eval_tasks'] = args.eval_tasks
        report['eval_reference'] = args.eval_reference
        with open(args.acceptance_out, 'w') as f:
            json.dump(report, f, indent=2, ensure_ascii=False)
        print('ACCEPTANCE', 'PASS' if report['passed'] else 'FAIL')
        return 0 if report['passed'] else 1

    with open(args.exclusion) as f:
        excluded_tasks = tasks_from_jsonable(json.load(f)['tasks'])
    excluded = {position_key(t['block_pos']) for t in excluded_tasks}

    def make_pool(seed):
        pool, _ = generate_tasks(env.chain, seed=seed,
                                 count=args.pool_per_seed)
        return pool

    arrays, sidecar = collect(
        env, runner, make_pool, excluded, seed_start=args.seed_start,
        target_total=args.target_total,
        target_branch_close=args.target_branch_close,
        task_cap=args.task_cap,
        max_trials_per_task=args.max_trials_per_task, urdf_path=args.urdf)
    summary = sidecar['summary']
    summary['checkpoint'] = args.checkpoint
    summary['exclusion_tasks'] = len(excluded_tasks)
    summary['exclusion_positions'] = len(excluded)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    write_staging(args.out, arrays, sidecar)
    print(f'staged {len(sidecar["episodes"])} episodes to {args.out}')
    if args.base_staging is not None:
        merge_staging(args.base_staging, arrays, sidecar, args.merged_out)
        print(f'merged staging written to {args.merged_out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
