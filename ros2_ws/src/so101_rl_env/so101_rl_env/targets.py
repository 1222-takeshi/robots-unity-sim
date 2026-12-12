"""評価目標の生成（docs/so101/rl_prep.md の事前登録どおり）。

アーム5関節を制限の内側（両端から MARGIN_RAD 内側）で一様サンプルし、
前方運動学で手先位置を目標にする。到達可能な姿勢から作るため、
少なくとも1つの正解姿勢が存在する。
"""

import numpy as np

EVAL_SEED = 20261123
EVAL_COUNT = 100
MARGIN_RAD = 0.1


def sample_config(rng, chain):
    """ランダムなアーム姿勢 {関節名: 角度} を1つ作る（gripper は 0）。"""
    q = {}
    for name in chain.joint_names:
        lower, upper = chain.limits[name]
        q[name] = float(rng.uniform(lower + MARGIN_RAD, upper - MARGIN_RAD))
    return q


def sample_target(rng, chain):
    """ランダムな目標位置 (3,) [m] を1つ作る。"""
    return chain.tcp_position(sample_config(rng, chain))


def eval_target_configs(chain):
    """評価用の固定した姿勢の集合（EVAL_COUNT 個）。"""
    rng = np.random.default_rng(EVAL_SEED)
    return [sample_config(rng, chain) for _ in range(EVAL_COUNT)]


def eval_targets(chain):
    """評価用の固定した目標位置の集合 (EVAL_COUNT, 3) [m]。"""
    return np.array([chain.tcp_position(q) for q in eval_target_configs(chain)])


HARD_AZIMUTH_DEG = 90.0


def target_azimuth_deg(target):
    """目標位置の方位角 [deg]（ベース原点から見た水平方向）。"""
    return float(np.degrees(np.arctan2(target[1], target[0])))


def sample_training_target(rng, chain, hard_fraction=0.0,
                           hard_azimuth_deg=HARD_AZIMUTH_DEG,
                           max_tries=100):
    """学習時の目標位置 (3,) [m] を1つ作る（第3ラウンドの事前登録）。

    確率 hard_fraction で、|方位角| >= hard_azimuth_deg の苦手領域から
    引く（リジェクションサンプリング、最大 max_tries 回まで引き直す）。
    それ以外は sample_target と同じ一様サンプリング。
    hard_fraction = 0 なら sample_target と完全に同じ列になる。
    """
    if hard_fraction > 0.0 and rng.random() < hard_fraction:
        for _ in range(max_tries):
            target = sample_target(rng, chain)
            if abs(target_azimuth_deg(target)) >= hard_azimuth_deg:
                return target
    return sample_target(rng, chain)
