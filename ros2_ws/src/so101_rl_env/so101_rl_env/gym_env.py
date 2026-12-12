"""So101ReachEnv の Gymnasium ラッパー（学習本体用）。

Stable-Baselines3 など Gymnasium 互換の学習基盤から使えるようにする。
このモジュールは gymnasium に依存するので、CI の素の pytest では
読み込まない（テストは env.py 等の軽いモジュールだけを対象にする）。
環境の定義そのものは docs/so101/rl_prep.md の事前登録どおりで、
ここでは形（観測・行動の空間）を Gymnasium に合わせるだけ。
"""

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from .env import MAX_STEP_RAD, OBS_DIM, So101ReachEnv
from .targets import HARD_AZIMUTH_DEG, sample_training_target


class So101ReachGymEnv(gym.Env):
    """手先の到達課題（reach v1）の Gymnasium 環境。"""

    metadata = {'render_modes': []}

    def __init__(self, urdf_path=None, hard_target_fraction=0.0,
                 hard_azimuth_deg=HARD_AZIMUTH_DEG):
        super().__init__()
        self.env = So101ReachEnv(urdf_path)
        self.hard_target_fraction = float(hard_target_fraction)
        self.hard_azimuth_deg = float(hard_azimuth_deg)
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(OBS_DIM,), dtype=np.float32)
        self.action_space = spaces.Box(
            low=-MAX_STEP_RAD, high=MAX_STEP_RAD, shape=(6,),
            dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if options and 'target' in options:
            target = options['target']
        else:
            # 学習時の目標は評価と同じ生成法でランダムにサンプルする
            # （docs/so101/rl_training.md の事前登録どおり）。
            # 第3ラウンドでは苦手領域への重点配分（hard_target_fraction）
            # を学習時だけに適用する。既定 0 では従来どおり。
            target = sample_training_target(
                self.np_random, self.env.chain,
                self.hard_target_fraction, self.hard_azimuth_deg)
        obs = self.env.reset(target=target)
        return obs.astype(np.float32), {}

    def step(self, action):
        obs, reward, terminated, truncated, info = self.env.step(
            np.asarray(action, dtype=float))
        return obs.astype(np.float32), float(reward), terminated, truncated, info
