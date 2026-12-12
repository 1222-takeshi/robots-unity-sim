"""SO-101 reach 課題の軽量環境（docs/so101/rl_prep.md の事前登録どおり）。

運動学のみ・理想追従。行動の丸め方（速度上限 × dt、関節範囲への
切り詰め）はドライバ（so101_hardware）と同じ考え方に揃える。
ROS の通信部品には依存しない。
"""

import numpy as np

from .kinematics import load_chain
from .urdf import default_urdf_path

# ドライバ契約（so101_hardware の較正・URDF と一致させる関節の並び）。
JOINT_NAMES = ('shoulder_pan', 'shoulder_lift', 'elbow_flex',
               'wrist_flex', 'wrist_roll', 'gripper')
DT = 0.02                    # 制御周期 [s]（ドライバの 50 Hz）
MAX_VELOCITY_RAD_S = 2.0     # ドライバの速度上限
MAX_STEP_RAD = MAX_VELOCITY_RAD_S * DT   # 1 ステップで動ける量 = 0.04 rad
SUCCESS_TOL_M = 0.02         # 成功とみなす距離 [m]
MAX_STEPS = 250              # 制限時間（250 × 0.02 s = 5.0 s）
SUCCESS_BONUS = 10.0
SMOOTHNESS_WEIGHT = 0.01
OBS_DIM = 15


class So101ReachEnv:
    """手先を指定の目標位置へ到達させる課題（reach v1）。"""

    def __init__(self, urdf_path=None):
        self.chain = load_chain(urdf_path or default_urdf_path())
        self.lower = np.array([self.chain.limits[n][0] for n in JOINT_NAMES])
        self.upper = np.array([self.chain.limits[n][1] for n in JOINT_NAMES])
        self.q = np.zeros(len(JOINT_NAMES))
        self.target = np.zeros(3)
        self.steps = 0
        self._prev_dq = np.zeros(len(JOINT_NAMES))

    # -- 内部 ------------------------------------------------------------
    def _q_dict(self):
        return dict(zip(JOINT_NAMES, self.q))

    def tcp(self):
        return self.chain.tcp_position(self._q_dict())

    def distance(self):
        return float(np.linalg.norm(self.target - self.tcp()))

    def _obs(self):
        tcp = self.tcp()
        return np.concatenate([self.q, tcp, self.target, self.target - tcp])

    # -- 公開 API ----------------------------------------------------------
    def reset(self, target=None, seed=None):
        """開始姿勢はホーム（全関節 0）固定。target は [m] の (3,) 配列。

        target を省略した場合は seed から目標を1つサンプルする
        （targets.sample_target と同じ生成法。学習側の利用を想定）。
        """
        from .targets import sample_target
        self.q = np.zeros(len(JOINT_NAMES))
        self.steps = 0
        self._prev_dq = np.zeros(len(JOINT_NAMES))
        if target is None:
            rng = np.random.default_rng(seed)
            target = sample_target(rng, self.chain)
        self.target = np.array(target, dtype=float)
        return self._obs()

    def step(self, action):
        """action: 6 関節ぶんの「1ステップで動かす量」[rad]。

        戻り値: (観測, 報酬, terminated, truncated, info)。
        info には distance / success / steps を入れる。
        """
        action = np.asarray(action, dtype=float)
        clipped = np.clip(action, -MAX_STEP_RAD, MAX_STEP_RAD)
        new_q = np.clip(self.q + clipped, self.lower, self.upper)
        dq = new_q - self.q          # 実際に書かれる増分（ドライバの書く値）
        self.q = new_q
        self.steps += 1

        dist = self.distance()
        success = bool(dist <= SUCCESS_TOL_M)
        reward = -dist - SMOOTHNESS_WEIGHT * float(np.sum(np.abs(
            dq - self._prev_dq)))
        if success:
            reward += SUCCESS_BONUS
        self._prev_dq = dq

        terminated = success or not np.all(np.isfinite(self.q))
        truncated = (not terminated) and self.steps >= MAX_STEPS
        info = {'distance': dist, 'success': success, 'steps': self.steps}
        return self._obs(), reward, terminated, truncated, info
