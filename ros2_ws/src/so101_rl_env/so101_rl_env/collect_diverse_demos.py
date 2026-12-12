"""模倣学習の完全実演データ収集（初期多様化つき、強化学習用 venv）。

使い方:
  python -m so101_rl_env.collect_diverse_demos \
      --exclusion ~/so101_il_datasets/exclusion_eval_plus_v1_to_v8.json \
      --model ~/so101_rl_runs/reach_ppo_round3_20261124/best_model.zip \
      --out ~/so101_il_datasets/pick_place_sim_v10_full_staging

設計（事前登録記録（ミラーには含めない） の第17ラウンド段階Bの事前登録
どおり）:

- 教師（到達区間は PPO 第3ラウンドの最良方策、最終の寄せ以降は
  決め打ち手順。collect_demos.py の Teacher.run と同一）に、
  タスク開始から完了までの完全なエピソードを実行させる。
  途中開始の断片は作らない。記録は成功分のみ。
- 初期多様化として、タスクごとに試行順に決定的な乱数から
  初期関節姿勢への摂動（アーム 5 関節に各々独立な一様乱数
  −0.05〜+0.05 rad、グリッパは開のまま）を引き、環境の
  リセット直後に加えた状態をエピソードの開始状態とする。
  対象物配置のばらつきは候補生成そのもの（タスク分布の
  範囲内）で担う。
- 開始姿勢は sidecar の handover として記録し、再生検証
  （verify_dataset.py）はその姿勢を復元してから再生する。
- 配置候補は種から生成し、固定評価タスク集と既存の全学習
  配置（v1〜v8）と位置が完全一致する候補は採用しない。
  候補が尽きたら種を進める（最大 6 種まで）。目標に届かない
  場合は届いた件数をそのまま記録する。
- 出力は collect_demos.py と同じ中間形式（episodes.npz ＋
  collection_summary.json）で、LeRobot 形式への変換は
  write_lerobot.py が担う。
"""

import argparse
import json
import os

import numpy as np

from .collect_demos import RecordingEnv
from .env import JOINT_NAMES

PERTURB_BOUND_RAD = 0.05
MAX_SEEDS = 6
_GRIPPER_IDX = JOINT_NAMES.index('gripper')
_ARM_IDXS = [i for i in range(len(JOINT_NAMES)) if i != _GRIPPER_IDX]


def draw_perturbation(rng, bound=PERTURB_BOUND_RAD):
    """初期姿勢への摂動（アーム 5 関節ぶん）を 1 件引く。"""
    return rng.uniform(-bound, bound, size=len(_ARM_IDXS))


def perturbed_q(q, perturbation, lower, upper):
    """ホーム姿勢 q に摂動を加え、関節範囲に切り詰めた姿勢を返す。

    グリッパ次元は変えない（開のまま）。
    """
    out = np.array(q, dtype=float)
    for k, idx in enumerate(_ARM_IDXS):
        out[idx] = out[idx] + float(perturbation[k])
    return np.clip(out, lower, upper)


class PerturbedRecordingEnv(RecordingEnv):
    """リセット直後に初期姿勢へ摂動を加える記録用 env。

    教師（Teacher.run）は env.reset(task) を呼んでから手順を
    進めるため、reset の中で姿勢を差し替えれば、記録される
    最初の観測から摂動後の状態になる。
    """

    def __init__(self, env, perturbation):
        super().__init__(env)
        object.__setattr__(self, '_perturbation',
                           np.asarray(perturbation, dtype=float))

    def reset(self, task):
        super().reset(task)
        base = self._env
        base.q = perturbed_q(base.q, self._perturbation,
                             base.lower, base.upper)
        obs = base._obs()
        self._obs = obs
        return obs


def collect(tasks, perturbations, rl_model, urdf_path=None):
    """(タスク, 摂動) の列を教師に実行させ、(成功エピソード列,
    結果列) を返す。"""
    from .pickplace import PickPlaceEnv
    from .teacher import Teacher

    teacher = Teacher(rl_model)
    episodes = []
    results = []
    for task, delta in zip(tasks, perturbations):
        env = PerturbedRecordingEnv(PickPlaceEnv(urdf_path), delta)
        result = dict(teacher.run(env, task))
        result['color'] = task['color']
        result['block_pos'] = [float(v) for v in task['block_pos']]
        results.append(result)
        if result['success']:
            init_q = perturbed_q(np.zeros(len(JOINT_NAMES)), delta,
                                 env.lower, env.upper)
            episodes.append({'task': task, 'frames': list(env.frames),
                             'result': result,
                             'perturbation': np.asarray(delta, dtype=float),
                             'init_q': init_q})
    return episodes, results


def episode_entry(ep):
    """成功したエピソードの sidecar 項目。"""
    task = ep['task']
    result = ep['result']
    init_q = [float(v) for v in ep['init_q']]
    block_pos = [float(v) for v in task['block_pos']]
    return {'color': task['color'],
            'block_pos': block_pos,
            'steps': len(ep['frames']),
            'object_pos': result['object_pos'],
            'placed_distance_m': result['placed_distance_m'],
            'approach_plan': None,
            'source': 'full_demo',
            'init_q': init_q,
            'init_perturbation_rad':
                [float(v) for v in ep['perturbation']],
            # verify_dataset.py が再生の起点に使う。
            'handover': {'q': init_q, 'object_pos': block_pos,
                         'env_step': 0}}


def position_key(block_pos):
    """配置の一致判定のキー（小数9桁に丸めた位置）。"""
    return tuple(float(v) for v in np.round(block_pos, 9))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exclusion', required=True,
                        help='排除照合に使うタスク集 JSON（評価タスク集'
                             'と既存の全学習配置の和集合）')
    parser.add_argument('--model', required=True,
                        help='到達区間に使う PPO モデル（.zip）')
    parser.add_argument('--out', required=True,
                        help='ステージング先（中間形式の出力ディレクトリ）')
    parser.add_argument('--target-successes', type=int, default=400)
    parser.add_argument('--task-cap', type=int, default=800)
    parser.add_argument('--seed-start', type=int, default=20261221)
    parser.add_argument('--pool-per-seed', type=int, default=1000)
    parser.add_argument('--perturb-seed', type=int, default=20261222)
    parser.add_argument('--perturb-bound', type=float,
                        default=PERTURB_BOUND_RAD)
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)

    from stable_baselines3 import PPO

    from .kinematics import load_chain
    from .pickplace import generate_tasks, tasks_from_jsonable
    from .urdf import default_urdf_path

    with open(args.exclusion) as f:
        excluded_tasks = tasks_from_jsonable(json.load(f)['tasks'])
    excluded = {position_key(t['block_pos']) for t in excluded_tasks}

    model = PPO.load(args.model)
    chain = load_chain(args.urdf or default_urdf_path())
    rng = np.random.default_rng(args.perturb_seed)

    episodes = []
    entries = []
    arrays = {}
    all_results = []
    used = set()
    seeds_used = []
    tried = 0
    stop_reason = None
    for seed in range(args.seed_start, args.seed_start + MAX_SEEDS):
        if stop_reason is not None:
            break
        seeds_used.append(seed)
        pool, _ = generate_tasks(chain, seed=seed,
                                 count=args.pool_per_seed)
        for task in pool:
            key = position_key(task['block_pos'])
            if key in excluded or key in used:
                continue
            used.add(key)
            delta = draw_perturbation(rng, args.perturb_bound)
            eps, results = collect([task], [delta], model, args.urdf)
            tried += 1
            all_results.extend(results)
            for ep in eps:
                i = len(entries)
                arrays[f'ep{i}_obs'] = np.stack(
                    [o for o, _ in ep['frames']]).astype(np.float32)
                arrays[f'ep{i}_act'] = np.stack(
                    [a for _, a in ep['frames']]).astype(np.float32)
                entries.append(episode_entry(ep))
            episodes.extend(eps)
            if tried % 20 == 0:
                print(f'tried={tried} success_cum={len(entries)}',
                      flush=True)
            if len(entries) >= args.target_successes:
                stop_reason = 'target_reached'
                break
            if tried >= args.task_cap:
                stop_reason = 'task_cap'
                break
        print(f'pool seed={seed}: tried_cum={tried} '
              f'success_cum={len(entries)}', flush=True)
    stop_reason = stop_reason or 'pools_exhausted'

    breakdown = {}
    for r in all_results:
        if not r['success']:
            breakdown[r['failure_stage']] = \
                breakdown.get(r['failure_stage'], 0) + 1
    summary = {
        'tried': tried,
        'successes_recorded': len(entries),
        'failures': len(all_results)
                    - sum(1 for r in all_results if r['success']),
        'failure_breakdown': breakdown,
        'candidate_seeds_used': seeds_used,
        'perturb_seed': args.perturb_seed,
        'perturb_bound_rad': args.perturb_bound,
        'stop_reason': stop_reason,
        'teacher_success_rate_on_training_pool':
            (sum(1 for r in all_results if r['success']) / len(all_results)
             if all_results else 0.0),
    }
    print(json.dumps(summary, indent=2, ensure_ascii=False))

    from .collect_corrections import write_staging
    write_staging(args.out, arrays, {'summary': summary,
                                     'episodes': entries})
    print(f'staged {len(entries)} episodes to {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
