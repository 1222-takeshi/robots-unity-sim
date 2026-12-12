"""模倣学習の実演データ生成（先生役）と LeRobot 形式での記録。

使い方:
  python -m so101_rl_env.collect_demos \
      --candidates ~/so101_il_datasets/training_positions_seed20261129_candidate.json \
      --eval-tasks ~/so101_il_datasets/eval_tasks_seed20261128.json \
      --model ~/so101_rl_runs/reach_ppo_round3_20261124/best_model.zip \
      --out ~/so101_il_datasets/pick_place_sim_v1 \
      --target-successes 200

設計（設計メモの第1節どおり）:

- 先生役（teacher.Teacher）に学習データ側の配置でピック＆プレースを
  行わせ、成功した実演だけをデータセットに残す。失敗した実演は
  入れないが、件数と失敗段階の内訳は集計して残す。
- 記録の刻みは 50 Hz（環境の DT=0.02 秒そのまま）。観測は
  observation.state（関節状態6つ）と observation.object_state
  （対象物の位置3つ＋色 one-hot 4つ）、行動は action（関節目標の
  1ステップ増分6つ、そのステップで環境へ渡した列そのもの）。
  collect の image_fn(obs) フックは RGB uint8 (H, W, 3) を返す。
  reset と各 step の戻り観測から画像を保留し、次の行動を記録するとき
  その行動前の観測と同じ位置に画像を積む。画像は ep{i}_img に保存する。
- 配置候補が尽きて成功件数が目標に届かない場合は、種を変えて
  配置候補を追加生成する（評価タスク集・既存の学習配置と位置が
  完全一致する候補は採用しない）。使った種は集計に残す。
- 第5ラウンドの多様化実演では、--plan-mode varied / hover と
  --plan-seed で最終アプローチ区間だけに多様化計画を差し込む。
  計画の内容は結果と集計（collection_summary.json）に残す。
- 保存は2段階に分ける: このスクリプト（強化学習用の実行環境）では
  中間形式（episodes.npz ＋ collection_summary.json）をステージング
  先へ書き、LeRobot 形式への変換は write_lerobot.py（LeRobot 用の
  実行環境）が担う。理由: GPU ワークステーションの強化学習用 venv の torch と、
  lerobot が引く torchvision の版が噛み合わず、同一プロセスに
  両方を入れられないため。
"""

import argparse
import json
import os

import numpy as np

COLOR_JA = {'red': '赤', 'green': '緑', 'blue': '青', 'yellow': '黄'}


def task_text(color):
    return f'{COLOR_JA[color]}色のブロックを{COLOR_JA[color]}色の置き場へ運ぶ'


class RecordingEnv:
    """PickPlaceEnv を包み、(観測, 行動) の列を記録する。

    先生役が使う属性・メソッドは __getattr__ でそのまま委譲する。
    記録する観測は「そのステップの行動を決める前に見えていた観測」
    （reset の戻り値と step の戻り値を順につないだもの）。
    """

    def __init__(self, env, image_fn=None):
        object.__setattr__(self, '_env', env)
        object.__setattr__(self, 'frames', [])
        self.images = []
        self._image_fn = image_fn
        self._image = None
        object.__setattr__(self, '_obs', None)

    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, '_env'), name)

    def reset(self, task):
        obs = self._env.reset(task)
        self.frames = []
        self.images = []
        self._obs = obs
        if self._image_fn is not None:
            self._image = self._image_fn(obs).copy()
        return obs

    def step(self, action):
        self.frames.append((self._obs, np.asarray(action, dtype=float)))
        if self._image_fn is not None:
            self.images.append(self._image)
        obs, terminated, truncated, info = self._env.step(action)
        self._obs = obs
        if self._image_fn is not None:
            self._image = self._image_fn(obs).copy()
        return obs, terminated, truncated, info


def split_obs(obs, include_relative=False):
    """環境の観測 (20,) を LeRobot 用の特徴に分ける。

    include_relative が True のときは object_state の末尾に
    対象物位置 − 手先位置（観測に記録済みの tcp）の 3 を足す。
    """
    obs = np.asarray(obs, dtype=np.float32)
    state = obs[0:6]                       # 関節状態6つ
    object_state = np.concatenate([obs[9:12], obs[12:16]])  # 位置3＋色4
    if include_relative:
        object_state = np.concatenate([object_state, obs[9:12] - obs[6:9]])
    return state, object_state


def collect(tasks, rl_model, urdf_path=None, plan_mode='none',
            plan_seed=None, image_fn=None):
    """タスク列を先生役に実行させ、(成功エピソード列, 結果列) を返す。

    plan_mode が 'varied' / 'hover' のときは、タスクごとに
    最終アプローチの多様化計画を plan_seed の乱数から順に引いて
    先生役へ渡す（第5ラウンドの対策A）。'none'（既定）では
    計画なし＝従来の生成と同一になる。
    """
    from .pickplace import PickPlaceEnv
    from .teacher import Teacher, draw_approach_plan

    env = RecordingEnv(PickPlaceEnv(urdf_path), image_fn=image_fn)
    teacher = Teacher(rl_model)
    plan_rng = (np.random.default_rng(plan_seed)
                if plan_mode != 'none' else None)
    episodes = []
    results = []
    for task in tasks:
        plan = (draw_approach_plan(plan_rng, plan_mode)
                if plan_rng is not None else None)
        result = teacher.run(env, task, approach_plan=plan)
        result = dict(result)
        result['color'] = task['color']
        result['block_pos'] = [float(v) for v in task['block_pos']]
        results.append(result)
        if result['success']:
            episode = {'task': task, 'frames': list(env.frames),
                       'result': result}
            if image_fn is not None:
                episode['images'] = list(env.images)
            episodes.append(episode)
    return episodes, results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidates', required=True,
                        help='学習データ側の配置候補 JSON')
    parser.add_argument('--eval-tasks', required=True,
                        help='評価タスク集 JSON（重なり排除の照合用）')
    parser.add_argument('--model', required=True,
                        help='到達区間に使う PPO モデル（.zip）')
    parser.add_argument('--out', required=True,
                        help='ステージング先（中間形式の出力ディレクトリ）')
    parser.add_argument('--target-successes', type=int, default=200)
    parser.add_argument('--extra-seed-start', type=int, default=20261130)
    parser.add_argument('--plan-mode', choices=('none', 'varied', 'hover'),
                        default='none',
                        help='最終アプローチの多様化計画（第5ラウンド）')
    parser.add_argument('--plan-seed', type=int, default=20261203,
                        help='多様化計画を引く乱数の種')
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)

    from stable_baselines3 import PPO

    from .kinematics import load_chain
    from .object_definition_client import (load_generation_context,
                                           load_resolved_tasks,
                                           resolve_generated_tasks)
    from .pickplace import generate_tasks, tasks_to_jsonable
    from .urdf import default_urdf_path

    tasks, _ = load_resolved_tasks(task_path=args.candidates)
    with open(os.path.expanduser(args.candidates), encoding='utf-8') as f:
        cand_data = json.load(f)
    seeds_used = [cand_data.get('seed')]

    eval_tasks, _ = load_resolved_tasks(task_path=args.eval_tasks)
    eval_positions = {tuple(np.round(t['block_pos'], 9)) for t in eval_tasks}
    used_positions = set()

    model = PPO.load(args.model)
    chain = load_chain(args.urdf or default_urdf_path())

    episodes = []
    all_results = []
    extra_seed = args.extra_seed_start
    gen_ctx = None
    pool = list(tasks)
    while True:
        fresh = []
        for t in pool:
            key = tuple(np.round(t['block_pos'], 9))
            if key in eval_positions or key in used_positions:
                continue
            used_positions.add(key)
            fresh.append(t)
        if fresh:
            eps, results = collect(fresh, model, args.urdf,
                                   plan_mode=args.plan_mode,
                                   plan_seed=args.plan_seed)
            episodes.extend(eps)
            all_results.extend(results)
            print(f'pool seed={seeds_used[-1]}: tried={len(results)} '
                  f'success_cum={len(episodes)}', flush=True)
        if len(episodes) >= args.target_successes:
            break
        if len(pool) == 0 and not fresh:
            break
        # 配置候補を追加生成する（足りないぶんの倍程度を引く）。
        if gen_ctx is None:
            gen_ctx = load_generation_context()
        need = args.target_successes - len(episodes)
        raw_more, _ = generate_tasks(
            chain, seed=extra_seed, count=max(need * 2, 20),
            start_rest_z=gen_ctx.start_rest_center_height_m)
        more = resolve_generated_tasks(tasks_to_jsonable(raw_more), gen_ctx)
        seeds_used.append(extra_seed)
        extra_seed += 1
        pool = more
        if len(seeds_used) > 6:
            break

    episodes = episodes[:args.target_successes]
    breakdown = {}
    for r in all_results:
        if not r['success']:
            breakdown[r['failure_stage']] = \
                breakdown.get(r['failure_stage'], 0) + 1
    summary = {
        'tried': len(all_results),
        'successes_recorded': len(episodes),
        'failures': len(all_results) - sum(
            1 for r in all_results if r['success']),
        'failure_breakdown': breakdown,
        'candidate_seeds_used': seeds_used,
        'plan_mode': args.plan_mode,
        'plan_seed': args.plan_seed if args.plan_mode != 'none' else None,
        'teacher_success_rate_on_training_pool':
            (sum(1 for r in all_results if r['success']) / len(all_results)
             if all_results else 0.0),
    }
    print(json.dumps(summary, indent=2, ensure_ascii=False))

    # 中間形式でステージングへ保存する（LeRobot 変換は write_lerobot.py）。
    os.makedirs(args.out, exist_ok=True)
    arrays = {}
    for i, ep in enumerate(episodes):
        arrays[f'ep{i}_obs'] = np.stack(
            [o for o, _ in ep['frames']]).astype(np.float32)
        arrays[f'ep{i}_act'] = np.stack(
            [a for _, a in ep['frames']]).astype(np.float32)
        if 'images' in ep:
            assert len(ep['images']) == ep['result']['steps']
            arrays[f'ep{i}_img'] = np.asarray(ep['images'], dtype=np.uint8)
    np.savez_compressed(os.path.join(args.out, 'episodes.npz'), **arrays)
    print(f'staged {len(episodes)} episodes to {args.out}')

    sidecar = {'summary': summary,
               'episodes': [{'color': ep['task']['color'],
                             'block_pos': [float(v) for v in
                                           ep['task']['block_pos']],
                             'steps': ep['result']['steps'],
                             'object_pos': ep['result']['object_pos'],
                             'placed_distance_m':
                                 ep['result']['placed_distance_m'],
                             'approach_plan':
                                 ep['result'].get('approach_plan')}
                            for ep in episodes]}
    with open(os.path.join(args.out, 'collection_summary.json'), 'w') as f:
        json.dump(sidecar, f, indent=2, ensure_ascii=False)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
