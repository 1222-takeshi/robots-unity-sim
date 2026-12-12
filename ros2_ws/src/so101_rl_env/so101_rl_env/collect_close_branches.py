"""閉じ領域の分岐補正収集（lerobot 専用 venv）。

使い方:
  # 収集前の受入確認（データは保存しない）
  PYTHONPATH=ros2_ws/src/so101_rl_env \
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_close_branches \
      --acceptance --acceptance-out <受入確認の結果 JSON>

  # 収集
  PYTHONPATH=ros2_ws/src/so101_rl_env \
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_close_branches \
      --exclusion ~/so101_il_datasets/exclusion_eval_plus_v1_to_v10.json \
      --out ~/so101_il_datasets/pick_place_sim_v11_close_staging

設計（事前登録記録（ミラーには含めない） の第18ラウンド段階Bの事前登録
どおり）:

- 凍結した第17ラウンドの ACT 方策を新しい配置で実行し、
  チャンク推論時刻の状態（分岐点）から決め打ちの教師
  （Teacher.takeover）へ引き継ぐ。第8・第9ラウンドの分岐
  ロールアウトの仕組みを再利用し、分岐条件と記録範囲が
  異なる。実行時に介入する仕組みは作らず、学習データ側で
  「閉じるべきでない状態から寄せを続けて正しく閉じる」
  教師信号を増やす（第11ラウンドの分類ヘッドとの差分）。
- 分岐種別は branch_close（早閉じチャンクの開始状態、
  最優先）と branch_zone（チャンク開始時の距離が初めて
  0.08 m 以下になった開始状態）。適格条件はどちらも
  掴み前の条件（未掴み、掴みイベント未発生、対象物が
  初期位置から動いていない、未リリース）とし、
  branch_close はチャンク開始時のグリッパが閉しきい値
  未満であることも条件とする。同じチャンクが両方に
  該当する場合は主ラベルを branch_close とし候補は
  1 件とする。
- 教師試行はタスクあたり異なる開始状態から最大 2 件まで
  （branch_close → branch_zone の順）。記録するのは
  引き継ぎ時点から完了までの教師の軌道で、成功したもの
  だけを残す。方策の実行区間は記録しない。
- 教師の行動は記録形式（float32）と同じ精度に丸めてから
  環境へ渡す（takeover_from の Float32RecordingEnv）。
- 配置候補は種から生成し、固定評価タスク集と既存の全学習
  配置（v1〜v10）と位置が完全一致する候補は採用しない。
  候補が尽きたら種を進める（最大 6 種まで）。停止規則は
  記録成功が合計 300 件以上かつ branch_close が 150 件
  以上、タスク試行の上限は 900 件。目標に届かない場合は
  届いた件数をそのまま記録する。
- 出力は collect_demos.py と同じ中間形式（episodes.npz ＋
  collection_summary.json）。

受入確認（--acceptance）では、collect_early_branches の
run_acceptance_with_stages（固定評価の再現・複製
シミュレーションの一致・状態復元の完全性＋失敗段階の
一致）を使う。実行役と実行経路は要素2と共有するため、
この確認は要素2・要素3の両方の前提とする。
"""

import argparse
import json
import os

import numpy as np

from .act_common import POLICY_ENV_KEY, include_relative_from_shape
from .collect_branches import chunk_record, simulate_planned
from .collect_corrections import (classify_takeover_failure, state_of,
                                  takeover_from, write_staging)
from .collect_early_branches import (EarlyActRunner,
                                     run_acceptance_with_stages)
from .pickplace import (GRIPPER_CLOSED_THRESH, PickPlaceEnv,
                        generate_tasks, tasks_from_jsonable)

ZONE_MAX_M = 0.08            # branch_zone の距離の上限
MAX_SEEDS = 6                # 配置候補の種は開始から最大6個
TYPES = ('branch_close', 'branch_zone')
_ATTACHED_OBS_IDX = -1       # PickPlaceEnv の観測の末尾が掴み有無


def position_key(block_pos):
    """配置の一致判定のキー（小数9桁に丸めた位置）。"""
    return tuple(float(v) for v in np.round(block_pos, 9))


def rollout_records(env, task, runner, urdf_path=None):
    """方策を1タスク実行し、全チャンクのチャンク記録列を返す。

    掴みイベントが起きるまでは、各チャンクの実行予定列を
    複製環境で流して早閉じを検出する（chunk_record）。
    採取は副作用なし（ロールアウトは最後まで実行する）。
    """
    env.reset(task)
    runner.reset()
    records = []
    grasp_event_seen = False
    while True:
        action, planned = runner.act(env)
        if planned is not None:
            sim = None
            if not grasp_event_seen:
                sim = simulate_planned(state_of(env), task, planned,
                                       urdf_path, stop_at_grasp=True)
            records.append(chunk_record(env, task, len(records),
                                        grasp_event_seen, sim))
        _, terminated, truncated, info = env.step(action)
        grasp_event_seen = grasp_event_seen or bool(info['grasp_event'])
        if terminated or truncated:
            break
    return records


def classify_close_candidates(records):
    """チャンク記録列から、優先順位順の候補列を作る。

    branch_close はタスク内で最初の該当チャンクだけ、
    branch_zone は距離が初めて ZONE_MAX_M 以下になった
    チャンクだけに付ける。同じチャンクが両方に該当する
    場合は branch_close を主ラベルとし、候補は1件とする。
    """
    close_cand = None
    zone_cand = None
    for record in records:
        if not record['base_eligible']:
            continue
        if (close_cand is None and record['early_close']
                and record['gripper'] < GRIPPER_CLOSED_THRESH):
            close_cand = record
        if zone_cand is None and record['dist'] <= ZONE_MAX_M:
            zone_cand = record
        if close_cand is not None and zone_cand is not None:
            break
    candidates = []
    if close_cand is not None:
        types = ['branch_close']
        if (zone_cand is not None
                and zone_cand['chunk_index']
                == close_cand['chunk_index']):
            types.append('branch_zone')
            zone_cand = None
        candidates.append(dict(close_cand, types=types,
                               primary='branch_close'))
    if zone_cand is not None:
        candidates.append(dict(zone_cand, types=['branch_zone'],
                               primary='branch_zone'))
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


def gripper_at_close_start(frames, approach_steps):
    """閉じ段階の最初のフレームの観測のグリッパ値（無ければ None）。"""
    from .env import JOINT_NAMES
    idx = JOINT_NAMES.index('gripper')
    if approach_steps >= len(frames):
        return None
    return float(frames[approach_steps][0][idx])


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
            'source': 'close_branch',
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
            'gripper_at_branch': candidate['gripper'],
            'gripper_at_close_start': gripper_at_close_start(
                trial['frames'], result['approach_steps']),
            'reached_tol': result['reached_tol']}


def new_summary():
    return {'tried_tasks': 0,
            'recorded_episodes': 0,
            'recorded_frames': 0,
            'recorded_by_type': {t: 0 for t in TYPES},
            'recorded_frames_by_type': {t: 0 for t in TYPES},
            'trials_by_type': {t: 0 for t in TYPES},
            'candidates_by_type': {t: 0 for t in TYPES},
            'tasks_without_candidates': 0,
            'teacher_failure_breakdown': {},
            'takeover_failure_breakdown': {'approach': 0, 'grasp': 0,
                                           'postgrasp': 0},
            'candidate_seeds_used': [],
            'stop_reason': None}


def reached_stop(summary, target_total, target_branch_close, task_cap):
    """停止規則。止める理由を返す（続けるなら None）。"""
    if (summary['recorded_episodes'] >= target_total
            and summary['recorded_by_type']['branch_close']
            >= target_branch_close):
        return 'target_reached'
    if summary['tried_tasks'] >= task_cap:
        return 'task_cap'
    return None


def collect(env, runner, make_pool, excluded, seed_start=20261301,
            target_total=300, target_branch_close=150, task_cap=900,
            max_trials_per_task=2, urdf_path=None):
    """停止規則まで収集し、(配列の辞書, sidecar) を返す。"""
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
            records = rollout_records(env, task, runner, urdf_path)
            candidates = classify_close_candidates(records)
            summary['tried_tasks'] += 1
            if not candidates:
                summary['tasks_without_candidates'] += 1
            for candidate in candidates:
                for t in candidate['types']:
                    summary['candidates_by_type'][t] += 1
            for candidate in candidates[:max_trials_per_task]:
                trial = run_trial(task, candidate, urdf_path)
                result = trial['result']
                primary = candidate['primary']
                summary['trials_by_type'][primary] += 1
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
                summary['recorded_by_type'][primary] += 1
                summary['recorded_frames_by_type'][primary] += \
                    len(trial['frames'])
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
    summary['successes_recorded'] = len(entries)
    return arrays, {'summary': summary, 'episodes': entries}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint',
                        default=os.path.expanduser(
                            '~/so101_il_runs/act_pickplace_v17/'
                            'checkpoints/step-102000'),
                        help='実行する ACT 方策のチェックポイント')
    parser.add_argument('--dataset-root',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v10'),
                        help='正規化の統計を取るデータセット')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v10')
    parser.add_argument('--exclusion', default=None,
                        help='排除照合に使うタスク集 JSON（収集で必須）')
    parser.add_argument('--out', default=None,
                        help='閉じ領域分岐データのステージング先（収集で必須）')
    parser.add_argument('--seed-start', type=int, default=20261301)
    parser.add_argument('--pool-per-seed', type=int, default=1000)
    parser.add_argument('--target-total', type=int, default=300)
    parser.add_argument('--target-branch-close', type=int, default=150)
    parser.add_argument('--task-cap', type=int, default=900)
    parser.add_argument('--max-trials-per-task', type=int, default=2)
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
                            '~/so101_il_runs/act_pickplace_v17/'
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
        target_total=args.target_total,
        target_branch_close=args.target_branch_close,
        task_cap=args.task_cap,
        max_trials_per_task=args.max_trials_per_task,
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
