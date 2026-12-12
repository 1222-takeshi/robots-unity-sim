"""模倣学習の固定評価タスク集の生成と、先生役の成功率の実測（CLI）。

使い方:
  python -m so101_rl_env.eval_teacher \
      --tasks ~/so101_il_datasets/eval_tasks_seed20261128.json \
      --model ~/so101_rl_runs/reach_ppo_round3_20261124/best_model.zip \
      --out ~/so101_il_datasets/teacher_eval_seed20261128_results.json

タスク集ファイルが無ければ、種 20261128 で生成して保存してから
実測する（生成手順は pickplace.generate_tasks に固定）。
ファイルがあればそのタスク列（zone_color を含む）で測定する。
集計には全体の値に加え、組み合わせ（対象色→指定置き場色）ごとの
件数・成功数・成功率・失敗段階の内訳（by_combo）を出す。

先生役は決定的に動かす。評価の物差しは 設計メモの
事前登録案どおり（成功判定・合格線の式はここでは変えない）。
"""

import argparse
import json
import os

import numpy as np


def summarize_by_combo(results):
    """結果列を color × zone_color の組み合わせごとに集計する。

    キーは '対象色->指定置き場色'。並びは結果に現れた順。
    """
    combos = {}
    for r in results:
        combo = combos.setdefault(f"{r['color']}->{r['zone_color']}", {
            'color': r['color'], 'zone_color': r['zone_color'],
            'episodes': 0, 'successes': 0, 'success_rate': 0.0,
            'failure_breakdown': {}})
        combo['episodes'] += 1
        if r['success']:
            combo['successes'] += 1
        else:
            stage = r['failure_stage']
            combo['failure_breakdown'][stage] = \
                combo['failure_breakdown'].get(stage, 0) + 1
    for combo in combos.values():
        combo['success_rate'] = combo['successes'] / combo['episodes']
    return combos


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tasks', required=True, help='タスク集 JSON のパス')
    parser.add_argument('--model', default=None,
                        help='到達区間に使う PPO モデル（.zip）')
    parser.add_argument('--out', default=None, help='結果 JSON の出力先')
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)

    from .kinematics import load_chain
    from .pickplace import generate_tasks, tasks_from_jsonable, \
        tasks_to_jsonable
    from .teacher import evaluate_teacher
    from .urdf import default_urdf_path

    chain = load_chain(args.urdf or default_urdf_path())
    if os.path.exists(args.tasks):
        with open(args.tasks) as f:
            tasks = tasks_from_jsonable(json.load(f)['tasks'])
        generated_from = 'file'
        candidates = None
    else:
        tasks, candidates = generate_tasks(chain, seed=20261128, count=50)
        os.makedirs(os.path.dirname(args.tasks), exist_ok=True)
        with open(args.tasks, 'w') as f:
            json.dump({'seed': 20261128, 'count': len(tasks),
                       'candidates_drawn': candidates,
                       'tasks': tasks_to_jsonable(tasks)}, f, indent=2)
        generated_from = 'generated'

    model = None
    if args.model:
        from stable_baselines3 import PPO
        model = PPO.load(args.model)

    results, summary = evaluate_teacher(tasks, rl_model=model,
                                        urdf_path=args.urdf)
    summary['by_combo'] = summarize_by_combo(results)
    summary['tasks_source'] = generated_from
    summary['model'] = args.model
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    if args.out:
        with open(args.out, 'w') as f:
            json.dump({'summary': summary, 'results': results}, f, indent=2)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
