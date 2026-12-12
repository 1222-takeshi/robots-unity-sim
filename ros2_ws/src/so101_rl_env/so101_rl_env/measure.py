"""D3 の計測手段（docs/so101/rl_prep.md の事前登録に沿って測る）。

固定した評価目標の集合に対して、ランダム方策と決め打ち方策
（ヤコビ転置）の到達率と、環境の処理速度を測る。再現性（K4）の
確認のため、到達率の計測は同じ条件で2回行い、一致も記録する。

使い方: so101_rl_measure [--urdf PATH] [--output results.json]
"""

import argparse
import json
import platform
import sys
import time

import numpy as np

from .env import MAX_STEPS, So101ReachEnv
from .policies import RANDOM_SEED, jacobian_transpose_action, random_action
from .targets import eval_targets

SPEED_STEPS = 20000
SPEED_WARMUP_STEPS = 1000


def run_episode(env, target, action_fn):
    env.reset(target=target)
    while True:
        _, _, terminated, truncated, info = env.step(action_fn(env))
        if terminated or truncated:
            return info


def evaluate(env, targets, policy):
    """到達率と平均ステップ数を返す。policy は 'random' か 'jt'。"""
    if policy == 'random':
        rng = np.random.default_rng(RANDOM_SEED)
        action_fn = lambda e: random_action(rng)  # noqa: E731
    else:
        action_fn = lambda e: jacobian_transpose_action(  # noqa: E731
            e.chain, e.q, e.target)
    successes = 0
    steps_total = 0
    for target in targets:
        info = run_episode(env, target, action_fn)
        successes += int(info['success'])
        steps_total += info['steps']
    n = len(targets)
    return {'success_rate': successes / n, 'successes': successes,
            'episodes': n, 'mean_steps': steps_total / n}


def measure_speed(env, targets, steps=SPEED_STEPS, warmup=SPEED_WARMUP_STEPS):
    """単一環境の処理速度 [steps/s]（K3 の測り方どおり）。"""
    rng = np.random.default_rng(0)
    actions = rng.uniform(-0.04, 0.04, size=(warmup + steps, 6))
    index = 0
    env.reset(target=targets[0])
    target_i = 0

    def drive(count):
        nonlocal index, target_i
        for _ in range(count):
            _, _, terminated, truncated, _ = env.step(actions[index])
            index += 1
            if terminated or truncated:
                target_i = (target_i + 1) % len(targets)
                env.reset(target=targets[target_i])

    drive(warmup)
    start = time.perf_counter()
    drive(steps)
    elapsed = time.perf_counter() - start
    return steps / elapsed


def measure(urdf_path=None):
    env = So101ReachEnv(urdf_path)
    targets = eval_targets(env.chain)
    result = {
        'environment': {
            'platform': platform.platform(),
            'machine': platform.machine(),
            'python': sys.version.split()[0],
            'numpy': np.__version__,
        },
        'eval_targets': int(len(targets)),
        'max_steps_per_episode': MAX_STEPS,
    }
    for policy in ('random', 'jt'):
        runs = [evaluate(env, targets, policy) for _ in range(2)]
        result[policy] = {
            'success_rate': runs[0]['success_rate'],
            'successes': runs[0]['successes'],
            'episodes': runs[0]['episodes'],
            'mean_steps': runs[0]['mean_steps'],
            'repeat_success_rate': runs[1]['success_rate'],
            'reproducible': runs[0]['success_rate'] == runs[1]['success_rate'],
        }
    result['speed_steps_per_s'] = measure_speed(env, targets)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', default=None)
    parser.add_argument('--output', default=None)
    args = parser.parse_args(argv)
    result = measure(args.urdf)
    text = json.dumps(result, indent=2, ensure_ascii=False)
    print(text)
    if args.output:
        with open(args.output, 'w') as f:
            f.write(text + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
