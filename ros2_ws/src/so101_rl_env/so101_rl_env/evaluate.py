"""固定した評価手順での方策の評価（docs/so101/rl_training.md）。

D3 と同じ評価手順: 固定した目標の集合（targets.eval_targets、
seed = 20261123 の 100 個）に対して、開始姿勢ホームからエピソードを
回し、到達率を測る。方策は「観測 → 行動」の関数として受け取るので、
決め打ち方策でも学習方策（モデルの predict）でも同じ物差しで測れる。
このモジュールは numpy だけに依存する（学習基盤には依存しない）。
"""

import numpy as np

from .env import So101ReachEnv
from .targets import eval_targets


def evaluate_policy(action_fn, urdf_path=None):
    """action_fn(obs) -> action（6次元）で固定評価を行い、結果を返す。

    戻り値: {'success_rate', 'successes', 'episodes', 'mean_steps'}
    """
    env = So101ReachEnv(urdf_path)
    targets = eval_targets(env.chain)
    successes = 0
    steps_total = 0
    for target in targets:
        obs = env.reset(target=target)
        while True:
            obs, _, terminated, truncated, info = env.step(action_fn(obs))
            if terminated or truncated:
                successes += int(info['success'])
                steps_total += info['steps']
                break
    n = len(targets)
    return {'success_rate': successes / n, 'successes': successes,
            'episodes': n, 'mean_steps': steps_total / n}
