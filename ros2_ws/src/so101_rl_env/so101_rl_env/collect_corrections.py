"""DAgger 型（テイクオーバー方式）の修正データ収集（lerobot 専用 venv）。

使い方（ACT の推論が要るため lerobot 専用 venv で実行する）:
  PYTHONPATH=ros2_ws/src/so101_rl_env \\
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_corrections \\
      --checkpoint ~/so101_il_runs/act_pickplace_v7/checkpoints/step-050000 \\
      --candidates <種 20261209 の候補 JSON> \\
      --eval-tasks <評価タスク集と既存の全学習配置の和集合 JSON> \\
      --out ~/so101_il_datasets/pick_place_sim_v5_corrections_staging \\
      --base-staging ~/so101_il_datasets/pick_place_sim_v4_staging \\
      --merged-out ~/so101_il_datasets/pick_place_sim_v5_staging

設計（事前登録記録（ミラーには含めない） の段階Bの事前登録どおり）:

- 凍結した ACT 方策を新しい配置で実行し、引き継ぎトリガが
  成立した状態から決め打ちの教師（Teacher.takeover）へ引き継ぐ。
- トリガは entry（手先―対象物の距離が初めて ENTRY_DIST_M 以下に
  なったステップの直後の状態）と early_close（方策の行動が
  グリッパの閉しきい値を上向きに跨ぐ場合。実行前に判定し、
  その行動は実行しない）。同じステップで両方成立する場合は
  early_close を優先する。
- 記録するのは引き継ぎ時点から完了までの教師の軌道で、タスクが
  成功したものだけを残す。方策の実行区間は記録しない。
- --eval-tasks の位置と完全一致する候補は採用しない。既存の学習
  配置も除くため、和集合の JSON を渡す。候補が尽きたら種を変えて
  追加生成し、使った種は集計に残す。
- 出力は collect_demos.py と同じ中間形式（episodes.npz ＋
  collection_summary.json）で、LeRobot 形式への変換は
  write_lerobot.py が担う。
- --base-staging と --merged-out を両方指定すると、base の
  エピソードの後ろに修正エピソードを結合したステージングも書く。
- 教師の行動は、記録形式（float32）と同じ精度に丸めてから
  環境へ渡す（Float32RecordingEnv）。保存した行動列を再生する
  と実行結果が厳密に一致するための手当てで、教師の手順
  （目標・許容・予算）自体は変えない。丸めなしで実行すると、
  early_close のエピソードで開しきい値をわずかに跨げず、
  再生だけが失敗する場合があることを実装時に確認した。

torch / lerobot は main() の中で読み込む（モジュールの import
だけでは引かない）。
"""

import argparse
import json
import os

import numpy as np

from .collect_demos import RecordingEnv
from .env import JOINT_NAMES, MAX_STEP_RAD
from .pickplace import (GRIPPER_CLOSED_THRESH, PickPlaceEnv, generate_tasks,
                        tasks_from_jsonable)
from .teacher import Teacher

ENTRY_DIST_M = 0.06
TRIGGERS = ('entry', 'early_close')
_GRIPPER_IDX = JOINT_NAMES.index('gripper')
_ATTACHED_OBS_IDX = -1  # PickPlaceEnv の観測の末尾が掴み有無


def next_gripper_value(q_gripper, action_gripper, lower, upper):
    """行動を実行した後のグリッパ値（PickPlaceEnv.step と同じ丸め方）。"""
    step = np.clip(float(action_gripper), -MAX_STEP_RAD, MAX_STEP_RAD)
    return float(np.clip(float(q_gripper) + step, lower, upper))


def early_close_detected(q_gripper, action_gripper, lower, upper,
                         threshold=GRIPPER_CLOSED_THRESH):
    """次の行動でグリッパが閉しきい値を上向きに跨ぐなら True。"""
    after = next_gripper_value(q_gripper, action_gripper, lower, upper)
    return bool(q_gripper < threshold and after >= threshold)


def state_of(env):
    """引き継ぎに必要な環境状態（q・object_pos・steps）の控え。"""
    return {'q': np.array(env.q, dtype=float),
            'object_pos': np.array(env.object_pos, dtype=float),
            'steps': int(env.steps)}


def restore_env(env, task, state):
    """控えた状態を env に復元する（未掴み・未持ち上げの状態にする）。

    env は PickPlaceEnv そのものを渡す（RecordingEnv に渡すと、
    属性の差し替えが包んだ環境に届かない）。
    """
    env.reset(task)
    env.q = np.array(state['q'], dtype=float)
    env.object_pos = np.array(state['object_pos'], dtype=float)
    env.steps = int(state['steps'])
    env.attached = False
    env.grasp_offset = np.zeros(3)
    env.lift_streak = 0
    env.lift_achieved = False
    env.released = False
    return env


def rollout_until_trigger(env, task, select_action):
    """方策を実行し、(トリガ種別, 引き継ぎ起点の状態) を返す。

    select_action(env) は現在状態に対する行動 (6,) を返す。
    トリガが成立しないまま終わった場合は ('none', None)。
    """
    env.reset(task)
    while True:
        state = state_of(env)
        action = select_action(env)
        if not env.attached and early_close_detected(
                env.q[_GRIPPER_IDX], action[_GRIPPER_IDX],
                env.lower[_GRIPPER_IDX], env.upper[_GRIPPER_IDX]):
            return 'early_close', state
        _, terminated, truncated, info = env.step(action)
        if info['grasp_event']:
            # 実行前の判定で捉え切れなかった場合の安全網。
            return 'early_close', state
        if np.linalg.norm(env.tcp() - env.object_pos) <= ENTRY_DIST_M:
            return 'entry', state_of(env)
        if terminated or truncated:
            return 'none', None


class Float32RecordingEnv(RecordingEnv):
    """記録形式（float32）と同じ精度で行動を実行する記録用 env。"""

    def step(self, action):
        action = np.asarray(action, dtype=np.float32).astype(float)
        return super().step(action)


def takeover_from(task, state, urdf_path=None):
    """起点状態から教師に引き継ぐ。(記録用の env, 結果) を返す。"""
    base = PickPlaceEnv(urdf_path)
    env = Float32RecordingEnv(base)
    env.reset(task)
    restore_env(base, task, state)
    env._obs = base._obs()
    result = Teacher(rl_model=None).takeover(env, task)
    return env, result


def classify_takeover_failure(reached_tol, grasped):
    """引き継ぎ後の失敗を approach / grasp / postgrasp に分ける。"""
    if grasped:
        return 'postgrasp'
    return 'grasp' if reached_tol else 'approach'


def run_trial(env, task, select_action, urdf_path=None):
    """1試行（方策の実行→引き継ぎ）を行い、結果の辞書を返す。"""
    trigger, state = rollout_until_trigger(env, task, select_action)
    if trigger == 'none':
        return {'trigger': trigger}
    rec_env, result = takeover_from(task, state, urdf_path)
    frames = list(rec_env.frames)
    # 掴めたかは、記録した観測列と最後の観測の掴み有無で見る。
    grasped = any(obs[_ATTACHED_OBS_IDX] > 0.5
                  for obs in [o for o, _ in frames] + [rec_env._obs])
    return {'trigger': trigger, 'state': state, 'result': result,
            'frames': frames, 'grasped': bool(grasped)}


def episode_entry(task, trial):
    """成功した試行の sidecar 項目。"""
    result = trial['result']
    state = trial['state']
    return {'color': task['color'],
            'block_pos': [float(v) for v in task['block_pos']],
            'steps': len(trial['frames']),
            'env_steps': result['steps'],
            'object_pos': result['object_pos'],
            'placed_distance_m': result['placed_distance_m'],
            'approach_plan': None,
            'source': 'correction',
            'trigger': trial['trigger'],
            'handover': {'q': [float(v) for v in state['q']],
                         'object_pos': [float(v)
                                        for v in state['object_pos']],
                         'env_step': state['steps']},
            'close_start_frame': result['approach_steps']}


def new_summary():
    return {'tried': 0,
            'successes_recorded': 0,
            'trigger_counts': {'entry': 0, 'early_close': 0, 'none': 0},
            'takeover_failure_breakdown': {'approach': 0, 'grasp': 0,
                                           'postgrasp': 0},
            'takeover_failures_detail': {},
            'candidate_seeds_used': [],
            'recorded_episodes': {k: 0 for k in TRIGGERS},
            'recorded_frames': {k: 0 for k in TRIGGERS}}


def add_trial(summary, trial):
    """1試行ぶんを集計に足す。"""
    trigger = trial['trigger']
    summary['tried'] += 1
    summary['trigger_counts'][trigger] += 1
    if trigger == 'none':
        return
    result = trial['result']
    if result['success']:
        summary['successes_recorded'] += 1
        summary['recorded_episodes'][trigger] += 1
        summary['recorded_frames'][trigger] += len(trial['frames'])
        return
    kind = classify_takeover_failure(result['reached_tol'], trial['grasped'])
    summary['takeover_failure_breakdown'][kind] += 1
    detail = summary['takeover_failures_detail']
    stage = result['failure_stage']
    detail[stage] = detail.get(stage, 0) + 1


def write_staging(out_dir, arrays, sidecar):
    """中間形式（episodes.npz ＋ collection_summary.json）を書く。"""
    os.makedirs(out_dir, exist_ok=True)
    np.savez_compressed(os.path.join(out_dir, 'episodes.npz'), **arrays)
    with open(os.path.join(out_dir, 'collection_summary.json'), 'w') as f:
        json.dump(sidecar, f, indent=2, ensure_ascii=False)


def merge_staging(base_dir, arrays, sidecar, merged_out):
    """base の後ろに修正エピソードを足したステージングを書く。"""
    with open(os.path.join(base_dir, 'collection_summary.json')) as f:
        base = json.load(f)
    n_base = len(base['episodes'])
    merged = {}
    with np.load(os.path.join(base_dir, 'episodes.npz')) as data:
        for i in range(n_base):
            for key in ('obs', 'act'):
                merged[f'ep{i}_{key}'] = data[f'ep{i}_{key}']
    n_new = len(sidecar['episodes'])
    for i in range(n_new):
        for key in ('obs', 'act'):
            merged[f'ep{n_base + i}_{key}'] = arrays[f'ep{i}_{key}']

    summary = dict(base['summary'])
    if 'composition' in summary:
        # base 自身の内訳は上書きせずに残す。
        summary['base_composition'] = summary['composition']
    summary['successes_recorded'] = n_base + n_new
    summary['composition'] = {'base_episodes': n_base,
                              'correction_episodes': n_new,
                              'correction_generation': sidecar['summary']}
    write_staging(merged_out, merged,
                  {'summary': summary,
                   'episodes': base['episodes'] + sidecar['episodes']})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint', required=True,
                        help='実行する ACT 方策のチェックポイント')
    parser.add_argument('--candidates', required=True,
                        help='配置候補 JSON')
    parser.add_argument('--eval-tasks', required=True,
                        help='排除照合に使うタスク集 JSON')
    parser.add_argument('--dataset-root',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v4'),
                        help='正規化の統計を取るデータセット')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v4')
    parser.add_argument('--out', required=True,
                        help='修正データのステージング先')
    parser.add_argument('--target-successes', type=int, default=500)
    parser.add_argument('--extra-seed-start', type=int, default=20261210)
    parser.add_argument('--n-action-steps', type=int, default=50)
    parser.add_argument('--base-staging', default=None,
                        help='結合する元のステージング')
    parser.add_argument('--merged-out', default=None,
                        help='結合したステージングの出力先')
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)

    # 結合の指定の誤りは、長い収集を始める前に止める。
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

    from .act_common import policy_observation, renamed_stats

    with open(args.candidates) as f:
        cand_data = json.load(f)
    pool = tasks_from_jsonable(cand_data['tasks'])
    with open(args.eval_tasks) as f:
        eval_tasks = tasks_from_jsonable(json.load(f)['tasks'])
    eval_positions = {tuple(np.round(t['block_pos'], 9)) for t in eval_tasks}
    used_positions = set()

    base_ds = LeRobotDataset(args.dataset_repo_id, root=args.dataset_root)
    stats = renamed_stats(base_ds)
    policy = ACTPolicy.from_pretrained(args.checkpoint)
    policy.config.n_action_steps = args.n_action_steps
    policy.eval()
    preprocessor, postprocessor = make_act_pre_post_processors(
        policy.config, dataset_stats=stats)

    def select_action(env):
        obs = policy_observation(env)
        batch = {k: torch.from_numpy(v).unsqueeze(0) for k, v in obs.items()}
        action = postprocessor(policy.select_action(preprocessor(batch)))
        return action.squeeze(0).cpu().numpy().astype(float)

    env = PickPlaceEnv(args.urdf)
    arrays = {}
    entries = []
    summary = new_summary()
    seeds_used = summary['candidate_seeds_used']
    seeds_used.append(cand_data.get('seed'))
    extra_seed = args.extra_seed_start
    while True:
        for task in pool:
            if len(entries) >= args.target_successes:
                break
            key = tuple(np.round(task['block_pos'], 9))
            if key in eval_positions or key in used_positions:
                continue
            used_positions.add(key)
            policy.reset()
            trial = run_trial(env, task, select_action, args.urdf)
            add_trial(summary, trial)
            if trial['trigger'] != 'none' and trial['result']['success']:
                i = len(entries)
                arrays[f'ep{i}_obs'] = np.stack(
                    [o for o, _ in trial['frames']]).astype(np.float32)
                arrays[f'ep{i}_act'] = np.stack(
                    [a for _, a in trial['frames']]).astype(np.float32)
                entries.append(episode_entry(task, trial))
            if summary['tried'] % 20 == 0:
                print(f'tried={summary["tried"]} '
                      f'success_cum={len(entries)}', flush=True)
        print(f'pool seed={seeds_used[-1]}: tried_cum={summary["tried"]} '
              f'success_cum={len(entries)}', flush=True)
        if len(entries) >= args.target_successes or len(seeds_used) > 6:
            break
        # 配置候補を追加生成する（足りないぶんの倍程度を引く）。
        need = args.target_successes - len(entries)
        pool, _ = generate_tasks(env.chain, seed=extra_seed,
                                 count=max(need * 2, 20))
        seeds_used.append(extra_seed)
        extra_seed += 1

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    if len(entries) < args.target_successes:
        print(f'警告: 目標 {args.target_successes} 件に届きません'
              f'（{len(entries)} 件）')
    sidecar = {'summary': summary, 'episodes': entries}
    write_staging(args.out, arrays, sidecar)
    print(f'staged {len(entries)} episodes to {args.out}')
    if args.base_staging is not None:
        merge_staging(args.base_staging, arrays, sidecar, args.merged_out)
        print(f'merged staging written to {args.merged_out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
