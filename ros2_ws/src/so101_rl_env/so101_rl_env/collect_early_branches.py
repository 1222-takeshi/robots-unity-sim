"""序盤分岐の教師引き継ぎ収集（lerobot 専用 venv）。

使い方:
  # 収集前の受入確認（データは保存しない）
  PYTHONPATH=ros2_ws/src/so101_rl_env \
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_early_branches \
      --acceptance --acceptance-out <受入確認の結果 JSON>

  # 収集
  PYTHONPATH=ros2_ws/src/so101_rl_env \
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_early_branches \
      --exclusion ~/so101_il_datasets/exclusion_eval_plus_v1_to_v8.json \
      --out ~/so101_il_datasets/pick_place_sim_v10_early_staging

設計（事前登録記録（ミラーには含めない） の第17ラウンド段階Bの事前登録
どおり）:

- 凍結した第10ラウンド方策を新しい配置で実行し、序盤
  （最初の 150 ステップ以内）のチャンク推論境界のうち
  環境ステップ 50 と 100（チャンク番号 1 と 2）の開始状態
  から、決め打ちの教師（Teacher.takeover）へ引き継ぐ。
  第8・第9ラウンドの分岐ロールアウトの仕組みを序盤に
  限定して再利用するもので、引き継ぎはタスク開始からの
  方策実行の流れの中で起きる。
- 適格条件は第9ラウンドと同じ掴み前の条件（未掴み、掴み
  イベント未発生、対象物が初期位置から動いていない、
  未リリース）。
- 記録するのは引き継ぎ時点から完了までの教師の軌道で、
  成功したものだけを残す。方策の実行区間は記録しない。
- 教師の行動は記録形式（float32）と同じ精度に丸めてから
  環境へ渡す（takeover_from の Float32RecordingEnv）。
- 配置候補は種から生成し、固定評価タスク集と既存の全学習
  配置（v1〜v8）と位置が完全一致する候補は採用しない。
  候補が尽きたら種を進める（最大 6 種まで）。目標に届かない
  場合は届いた件数をそのまま記録する。
- 出力は collect_demos.py と同じ中間形式（episodes.npz ＋
  collection_summary.json）。

受入確認（--acceptance）では、collect_branches の
run_acceptance（固定評価の再現・複製シミュレーションの
一致・状態復元の完全性）に、タスクごとの失敗段階の一致を
加えて判定する。
"""

import argparse
import json
import os

import numpy as np

from .act_common import (POLICY_ENV_KEY, include_relative_from_shape,
                         policy_observation)
from .collect_branches import ActRunner, run_acceptance
from .collect_corrections import (classify_takeover_failure, state_of,
                                  takeover_from, write_staging)
from .pickplace import PickPlaceEnv, generate_tasks, tasks_from_jsonable

BRANCH_STEPS = (50, 100)     # チャンク番号 1 と 2 の開始ステップ
MAX_SEEDS = 6                # 配置候補の種は開始から最大6個
_ATTACHED_OBS_IDX = -1       # PickPlaceEnv の観測の末尾が掴み有無


def position_key(block_pos):
    """配置の一致判定のキー（小数9桁に丸めた位置）。"""
    return tuple(float(v) for v in np.round(block_pos, 9))


class EarlyActRunner(ActRunner):
    """観測の相対ベクトルの有無を方策の設定に合わせる実行役。

    collect_branches.ActRunner は第8ラウンド方策（相対ベクトル
    なし 7 次元）の前提で policy_observation を既定のまま呼ぶ。
    第10ラウンド方策は相対ベクトル入り 10 次元のため、
    eval_act.py と同じく設定の形から有無を推定して渡す。
    それ以外の数値経路（推論・後処理・予定列の読み方）は
    ActRunner と同一にする。
    """

    def __init__(self, *args, include_relative=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.include_relative = include_relative

    def act(self, env):
        inference = len(self.policy._action_queue) == 0
        batch = self.preprocessor(self.to_batch(
            policy_observation(env,
                               include_relative=self.include_relative)))
        action = self._to_env_action(self.policy.select_action(batch))
        if not inference:
            return action, None
        rest = [self._to_env_action(a)
                for a in list(self.policy._action_queue)]
        return action, [action] + rest


def branch_candidates(env, task, grasp_event_seen):
    """現在の状態が分岐点として適格なら候補の辞書を返す。

    env は分岐点（BRANCH_STEPS のいずれか）にいる前提で呼ぶ。
    適格でない場合は None。
    """
    if (grasp_event_seen or env.attached or env.released
            or not np.array_equal(
                env.object_pos,
                np.asarray(task['block_pos'], dtype=float))):
        return None
    snapshot = state_of(env)
    return {'chunk_index': int(snapshot['steps'] // 50),
            'snapshot': snapshot,
            'env_step': int(snapshot['steps']),
            'dist': float(np.linalg.norm(env.tcp() - env.object_pos))}


def rollout_snapshots(env, task, runner):
    """方策を1タスク実行し、序盤の分岐候補の列を返す。

    候補はチャンク番号の昇順（ステップ 50 → 100）。
    ロールアウト自体は最後まで実行する（採取は副作用なし）。
    """
    env.reset(task)
    runner.reset()
    candidates = []
    grasp_event_seen = False
    while True:
        if env.steps in BRANCH_STEPS:
            candidate = branch_candidates(env, task, grasp_event_seen)
            if candidate is not None:
                candidates.append(candidate)
        action, _planned = runner.act(env)
        _, terminated, truncated, info = env.step(action)
        grasp_event_seen = grasp_event_seen or bool(info['grasp_event'])
        if terminated or truncated:
            break
    return candidates


def run_trial(task, candidate, urdf_path=None):
    """分岐状態から教師を実行し、試行の辞書を返す。"""
    rec_env, result = takeover_from(task, candidate['snapshot'],
                                    urdf_path)
    frames = list(rec_env.frames)
    grasped = any(obs[_ATTACHED_OBS_IDX] > 0.5
                  for obs in [o for o, _ in frames] + [rec_env._obs])
    return {'candidate': candidate, 'result': result,
            'frames': frames, 'grasped': bool(grasped)}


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
            'source': 'early_branch',
            'branch': {'chunk_index': candidate['chunk_index'],
                       'env_step': env_step,
                       'dist_m': candidate['dist']},
            # verify_dataset.py が再生の起点に使う。
            'handover': {'q': q, 'object_pos': object_pos,
                         'env_step': env_step},
            'close_start_frame': result['approach_steps']}


def new_summary():
    return {'tried_tasks': 0,
            'recorded_episodes': 0,
            'recorded_frames': 0,
            'recorded_by_chunk': {str(s // 50): 0 for s in BRANCH_STEPS},
            'trials': 0,
            'tasks_without_candidates': 0,
            'teacher_failure_breakdown': {},
            'takeover_failure_breakdown': {'approach': 0, 'grasp': 0,
                                           'postgrasp': 0},
            'candidate_seeds_used': [],
            'stop_reason': None}


def reached_stop(summary, target_total, task_cap):
    """停止規則。止める理由を返す（続けるなら None）。"""
    if summary['recorded_episodes'] >= target_total:
        return 'target_reached'
    if summary['tried_tasks'] >= task_cap:
        return 'task_cap'
    return None


def collect(env, runner, make_pool, excluded, seed_start=20261241,
            target_total=300, task_cap=600, urdf_path=None):
    """停止規則まで収集し、(配列の辞書, sidecar) を返す。"""
    arrays = {}
    entries = []
    summary = new_summary()
    used = set()
    reason = reached_stop(summary, target_total, task_cap)
    for seed in range(seed_start, seed_start + MAX_SEEDS):
        if reason is not None:
            break
        summary['candidate_seeds_used'].append(seed)
        for task in make_pool(seed):
            key = position_key(task['block_pos'])
            if key in excluded or key in used:
                continue
            used.add(key)
            candidates = rollout_snapshots(env, task, runner)
            summary['tried_tasks'] += 1
            if not candidates:
                summary['tasks_without_candidates'] += 1
            for candidate in candidates:
                trial = run_trial(task, candidate, urdf_path)
                summary['trials'] += 1
                result = trial['result']
                if not result['success']:
                    kind = classify_takeover_failure(
                        result['reached_tol'], trial['grasped'])
                    summary['takeover_failure_breakdown'][kind] += 1
                    breakdown = summary['teacher_failure_breakdown']
                    stage = result['failure_stage']
                    breakdown[stage] = breakdown.get(stage, 0) + 1
                    continue
                i = len(entries)
                arrays[f'ep{i}_obs'] = np.stack(
                    [o for o, _ in trial['frames']]).astype(np.float32)
                arrays[f'ep{i}_act'] = np.stack(
                    [a for _, a in trial['frames']]).astype(np.float32)
                entries.append(episode_entry(task, trial))
                summary['recorded_episodes'] += 1
                summary['recorded_frames'] += len(trial['frames'])
                summary['recorded_by_chunk'][
                    str(candidate['chunk_index'])] += 1
            if summary['tried_tasks'] % 20 == 0:
                print(f'tried={summary["tried_tasks"]} '
                      f'success_cum={len(entries)}', flush=True)
            reason = reached_stop(summary, target_total, task_cap)
            if reason is not None:
                break
        print(f'pool seed={seed}: tried_cum={summary["tried_tasks"]} '
              f'success_cum={len(entries)}', flush=True)
    summary['stop_reason'] = reason or 'pools_exhausted'
    summary['successes_recorded'] = len(entries)
    return arrays, {'summary': summary, 'episodes': entries}


def run_acceptance_with_stages(env, runner, tasks, reference,
                               urdf_path=None):
    """run_acceptance に失敗段階の一致を加えた受入確認。"""
    report = run_acceptance(env, runner, tasks, reference, urdf_path)
    expected = reference['results']
    stage_mismatched = [
        o['index'] for o in report['results']
        if o['index'] < len(expected)
        and o['failure_stage'] != expected[o['index']]['failure_stage']]
    report['stage_reproduction'] = {
        'ok': bool(not stage_mismatched
                   and len(tasks) == len(expected)),
        'mismatched_indices': stage_mismatched}
    report['passed'] = bool(report['passed']
                            and report['stage_reproduction']['ok'])
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint',
                        default=os.path.expanduser(
                            '~/so101_il_runs/act_pickplace_v10/'
                            'checkpoints/step-078000'),
                        help='実行する ACT 方策のチェックポイント')
    parser.add_argument('--dataset-root',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v7'),
                        help='正規化の統計を取るデータセット')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v7')
    parser.add_argument('--exclusion', default=None,
                        help='排除照合に使うタスク集 JSON（収集で必須）')
    parser.add_argument('--out', default=None,
                        help='序盤分岐データのステージング先（収集で必須）')
    parser.add_argument('--seed-start', type=int, default=20261241)
    parser.add_argument('--pool-per-seed', type=int, default=1000)
    parser.add_argument('--target-total', type=int, default=300)
    parser.add_argument('--task-cap', type=int, default=600)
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
                            '~/so101_il_runs/act_pickplace_v10/'
                            'eval_final.json'))
    args = parser.parse_args(argv)

    if args.acceptance:
        if args.acceptance_out is None:
            parser.error('--acceptance には --acceptance-out が必要')
    else:
        if args.exclusion is None or args.out is None:
            parser.error('収集には --exclusion と --out が必要')

    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.act.processor_act import \
        make_act_pre_post_processors

    from .act_common import renamed_stats

    base_ds = LeRobotDataset(args.dataset_repo_id, root=args.dataset_root)
    stats = renamed_stats(base_ds)
    policy = ACTPolicy.from_pretrained(args.checkpoint)
    policy.config.n_action_steps = 50
    policy.eval()
    preprocessor, postprocessor = make_act_pre_post_processors(
        policy.config, dataset_stats=stats)

    def to_batch(obs):
        return {k: torch.from_numpy(v).unsqueeze(0) for k, v in obs.items()}

    runner = EarlyActRunner(
        policy, preprocessor, postprocessor, to_batch,
        include_relative=include_relative_from_shape(
            policy.config.input_features[POLICY_ENV_KEY].shape))
    env = PickPlaceEnv(args.urdf)

    if args.acceptance:
        with open(args.eval_tasks) as f:
            tasks = tasks_from_jsonable(json.load(f)['tasks'])
        with open(args.eval_reference) as f:
            reference = json.load(f)
        report = run_acceptance_with_stages(env, runner, tasks, reference,
                                            args.urdf)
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
        target_total=args.target_total, task_cap=args.task_cap,
        urdf_path=args.urdf)
    summary = sidecar['summary']
    summary['checkpoint'] = args.checkpoint
    summary['exclusion_tasks'] = len(excluded_tasks)
    summary['exclusion_positions'] = len(excluded)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    write_staging(args.out, arrays, sidecar)
    print(f'staged {len(sidecar["episodes"])} episodes to {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
