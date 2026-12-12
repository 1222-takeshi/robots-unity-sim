"""到達課題（reach v1）の PPO 学習（CLI）。

使い方: so101_rl_train [--total-steps N] [--n-envs N] [--seed N]
        [--eval-freq N] [--lr-schedule constant|linear]
        [--out-dir PATH] [--urdf PATH]

設定の正は docs/so101/rl_training.md の事前登録。引数の既定値は
第1ラウンドの登録（PPO、総ステップ数上限 2,000,000、並列 8、
100,000 ステップごとに固定評価、種 20261125、学習率は 3e-4 固定、
合格線は固定評価で到達率 90%）に合わせてある。第2ラウンドは
引数で総ステップ数 6,000,000・並列 16・種 20261126・
--lr-schedule linear（学習率を 3e-4 から 0 へ直線的に下げる）を
指定して実行する。第3ラウンドは、それに加えて
--hard-target-fraction 0.5（学習時に |方位角| >= 90° の苦手領域の
目標を確率 0.5 で出す重点配分）を指定して実行する。途中評価で
合格線に到達したら、その時点で学習を止め、最良のチェック
ポイントを確定する。

依存（stable-baselines3 / torch / gymnasium）は実行環境（GPU ワークステーション）側の
もので、CI の素の pytest には持ち込まない。置き場所の既定は
~/so101_rl_runs/reach_ppo_20261124。
"""

import argparse
import csv
import json
import os
import shutil

PASS_THRESHOLD = 0.90
INITIAL_LEARNING_RATE = 3e-4


def linear_lr_schedule(initial_lr):
    """学習率を initial_lr から 0 へ直線的に下げる予定表。

    Stable-Baselines3 の予定表の形式（学習の残り割合 1.0 → 0.0 を
    受けて、その時点の学習率を返す）に合わせた純粋関数。
    重い依存（stable-baselines3 等）は読まない。
    """
    def schedule(progress_remaining):
        return initial_lr * progress_remaining
    return schedule


def _make_env(rank, seed, urdf_path, hard_target_fraction=0.0):
    def _init():
        from stable_baselines3.common.monitor import Monitor

        from .gym_env import So101ReachGymEnv

        env = So101ReachGymEnv(
            urdf_path, hard_target_fraction=hard_target_fraction)
        env.reset(seed=seed + rank)
        return Monitor(env)
    return _init


def _build_callback(eval_freq, out_dir, urdf_path):
    import numpy as np
    from stable_baselines3.common.callbacks import BaseCallback

    from .evaluate import evaluate_policy

    class _Callback(BaseCallback):
        def __init__(self):
            super().__init__()
            self.eval_freq = eval_freq
            self.out_dir = out_dir
            self.urdf_path = urdf_path
            self.last_eval_at = 0
            self.best_rate = -1.0
            self.best_checkpoint = None
            self.reached_pass = False
            self.log_path = os.path.join(out_dir, 'eval_log.csv')
            os.makedirs(os.path.join(out_dir, 'checkpoints'), exist_ok=True)
            if not os.path.exists(self.log_path):
                with open(self.log_path, 'w', newline='') as f:
                    csv.writer(f).writerow(
                        ['timesteps', 'success_rate', 'successes',
                         'episodes', 'mean_steps'])

        def _evaluate(self):
            model = self.model

            def action_fn(obs):
                action, _ = model.predict(
                    np.asarray(obs, dtype=np.float32), deterministic=True)
                return action

            return evaluate_policy(action_fn, self.urdf_path)

        def _on_step(self):
            if self.num_timesteps - self.last_eval_at < self.eval_freq:
                return True
            self.last_eval_at = self.num_timesteps
            result = self._evaluate()
            rate = result['success_rate']
            with open(self.log_path, 'a', newline='') as f:
                csv.writer(f).writerow(
                    [self.num_timesteps, rate, result['successes'],
                     result['episodes'], f"{result['mean_steps']:.2f}"])
            ckpt = os.path.join(
                self.out_dir, 'checkpoints', f'ppo_{self.num_timesteps}')
            self.model.save(ckpt)
            print(f'[eval] steps={self.num_timesteps} '
                  f'success_rate={rate:.2f} mean_steps='
                  f"{result['mean_steps']:.1f}", flush=True)
            if rate > self.best_rate:
                self.best_rate = rate
                self.best_checkpoint = ckpt + '.zip'
                shutil.copyfile(
                    self.best_checkpoint,
                    os.path.join(self.out_dir, 'best_model.zip'))
            if rate >= PASS_THRESHOLD:
                self.reached_pass = True
                print(f'[eval] reached pass threshold '
                      f'{PASS_THRESHOLD:.2f}; stopping.', flush=True)
                return False
            return True

    return _Callback()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--total-steps', type=int, default=2_000_000)
    parser.add_argument('--n-envs', type=int, default=8)
    parser.add_argument('--seed', type=int, default=20261125)
    parser.add_argument('--eval-freq', type=int, default=100_000)
    parser.add_argument('--lr-schedule', choices=['constant', 'linear'],
                        default='constant',
                        help='学習率の予定表（既定は第1ラウンドと同じ固定）')
    parser.add_argument('--hard-target-fraction', type=float, default=0.0,
                        help='学習時に苦手領域（|方位角| >= 90°）の目標を'
                             '出す確率（第3ラウンドの事前登録。既定 0 は'
                             '第1・第2ラウンドと同じ一様サンプリング）')
    parser.add_argument('--out-dir', default=os.path.expanduser(
        '~/so101_rl_runs/reach_ppo_20261124'))
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)
    if not 0.0 <= args.hard_target_fraction <= 1.0:
        parser.error('--hard-target-fraction は 0 から 1 の範囲で指定する')

    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import SubprocVecEnv

    from .evaluate import evaluate_policy

    os.makedirs(args.out_dir, exist_ok=True)
    torch.set_num_threads(max(1, os.cpu_count() // args.n_envs))

    vec_env = SubprocVecEnv(
        [_make_env(rank, args.seed, args.urdf, args.hard_target_fraction)
         for rank in range(args.n_envs)])
    if args.lr_schedule == 'linear':
        learning_rate = linear_lr_schedule(INITIAL_LEARNING_RATE)
    else:
        learning_rate = INITIAL_LEARNING_RATE
    model = PPO(
        'MlpPolicy', vec_env, seed=args.seed, verbose=1,
        learning_rate=learning_rate, n_steps=1024, batch_size=256,
        n_epochs=10, gamma=0.99, gae_lambda=0.95, clip_range=0.2)
    callback = _build_callback(
        args.eval_freq, args.out_dir, args.urdf)
    model.learn(total_timesteps=args.total_steps, callback=callback)

    final_path = os.path.join(args.out_dir, 'final_model')
    model.save(final_path)

    def final_action_fn(obs):
        import numpy as np
        action, _ = model.predict(
            np.asarray(obs, dtype=np.float32), deterministic=True)
        return action

    final_eval = evaluate_policy(final_action_fn, args.urdf)
    summary = {
        'total_timesteps': int(model.num_timesteps),
        'best_success_rate': callback.best_rate,
        'best_checkpoint': callback.best_checkpoint,
        'reached_pass_threshold': bool(
            callback.reached_pass or final_eval['success_rate']
            >= PASS_THRESHOLD),
        'pass_threshold': PASS_THRESHOLD,
        'final_eval': final_eval,
        'seed': args.seed,
        'n_envs': args.n_envs,
        'lr_schedule': args.lr_schedule,
        'hard_target_fraction': args.hard_target_fraction,
    }
    with open(os.path.join(args.out_dir, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
    vec_env.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
