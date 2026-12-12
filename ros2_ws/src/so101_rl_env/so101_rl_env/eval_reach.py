"""学習済みモデルの固定評価（CLI）。

使い方: so101_rl_eval --model PATH [--urdf PATH]

D3 と同じ固定評価（目標 100 個・成功判定 0.02 m・250 ステップ）で、
学習済み PPO モデルの到達率を測り、JSON で出す。
Stable-Baselines3 の読み込みは実行時だけ（モジュールの import 時は
numpy と自前の評価モジュールだけに留める）。

docs/so101/rl_training.md の事前登録に沿う。
"""

import argparse
import json


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, help='PPO モデルのパス（.zip）')
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)

    from stable_baselines3 import PPO

    from .evaluate import evaluate_policy

    model = PPO.load(args.model)

    def action_fn(obs):
        action, _ = model.predict(obs, deterministic=True)
        return action

    result = evaluate_policy(action_fn, args.urdf)
    result['model'] = args.model
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
