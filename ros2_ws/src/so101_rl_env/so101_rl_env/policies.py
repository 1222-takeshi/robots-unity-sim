"""D3 の物差しにする方策（docs/so101/rl_prep.md の事前登録どおり）。

どちらも環境の外から行動（6 関節の増分 [rad]）を返すだけの関数。
"""

import numpy as np

from .env import JOINT_NAMES, MAX_STEP_RAD

RANDOM_SEED = 20261124


def random_action(rng):
    """各関節 ±MAX_STEP_RAD の一様乱数。"""
    return rng.uniform(-MAX_STEP_RAD, MAX_STEP_RAD, size=len(JOINT_NAMES))


def jacobian_transpose_action(chain, q, target):
    """ヤコビ転置による比例制御（決め打ち方策）。

    アーム5関節について Δq = J(q)ᵀ（目標 − 手先）。最大成分が
    MAX_STEP_RAD を超える場合は全体を比例縮小する。追加のゲインは
    掛けない。gripper の指令は 0。
    """
    q_dict = dict(zip(JOINT_NAMES, q))
    tcp = chain.tcp_position(q_dict)
    jac = chain.jacobian(q_dict)   # 列は chain.joint_names（アーム5関節）
    dq_arm = jac.T @ (np.asarray(target, dtype=float) - tcp)
    peak = np.max(np.abs(dq_arm)) if dq_arm.size else 0.0
    if peak > MAX_STEP_RAD:
        dq_arm = dq_arm * (MAX_STEP_RAD / peak)
    action = np.zeros(len(JOINT_NAMES))
    for i, name in enumerate(chain.joint_names):
        action[JOINT_NAMES.index(name)] = dq_arm[i]
    return action
