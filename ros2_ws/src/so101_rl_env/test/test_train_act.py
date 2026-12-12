"""模倣学習の損失重み（第2ラウンド: 次元ごと、第3ラウンド: 区間
ごとのフレーム重み）の単体テスト。

torch / lerobot は読まない（CI の pytest 環境に無いため）。
学習ループ側の torch 実装（train_act.compute_act_loss）は
act_common.weighted_l1 と同じ式で、重みの組み立てと重み付き
平均の式をここで固定する。torch 側と純正損失の一致は GPU ワークステーションの
試し学習前に別途確認する（第2ラウンドの実装記録）。
"""

import numpy as np

from so101_rl_env.act_common import (ACTION_DIM, GRIPPER_DIM,
                                     SEGMENT_APPROACH, SEGMENT_OTHER,
                                     SEGMENT_POSTGRASP,
                                     action_dim_weights,
                                     build_frame_weight_table,
                                     chunk_slice, find_grasp_events,
                                     weighted_l1)


def test_action_dim_weights_only_gripper():
    weights = action_dim_weights(ACTION_DIM, GRIPPER_DIM, 10.0)
    assert weights.shape == (ACTION_DIM,)
    assert weights[GRIPPER_DIM] == 10.0
    assert np.all(np.delete(weights, GRIPPER_DIM) == 1.0)


def test_weighted_l1_uniform_matches_plain_mean():
    abs_err = np.array([[[1.0, 2.0], [3.0, 4.0]]])
    mask = np.ones((1, 2, 1))
    weights = action_dim_weights(2, 1, 1.0)
    assert weighted_l1(abs_err, mask, weights) == 2.5


def test_weighted_l1_respects_mask():
    abs_err = np.array([[[1.0, 2.0], [100.0, 100.0]]])
    mask = np.array([[[1.0], [0.0]]])
    weights = action_dim_weights(2, 1, 1.0)
    assert weighted_l1(abs_err, mask, weights) == 1.5


def test_weighted_l1_gripper_weight():
    # 誤差がグリッパ次元だけにある場合、重み付き平均は
    # (0 * 1 + 6 * 10) / (1 + 10) になる。
    abs_err = np.array([[[0.0, 6.0]]])
    mask = np.ones((1, 1, 1))
    weights = action_dim_weights(2, 1, 10.0)
    assert weighted_l1(abs_err, mask, weights) == 60.0 / 11.0


def _toy_episode(n=120, close_start=60, closed_start=80,
                 open_start=100):
    """区間の境界が既知の、1エピソード分のグリッパ行動・状態。"""
    ga = np.zeros(n)
    ga[close_start:closed_start] = 0.04  # 閉指令
    ga[open_start:] = -0.04  # 開指令
    gs = np.zeros(n)
    gs[closed_start:] = 0.9  # 閉状態
    return ga, gs


def test_find_grasp_events():
    ga, gs = _toy_episode()
    assert find_grasp_events(ga, gs) == (60, 80, 100)


def test_find_grasp_events_missing():
    ga = np.zeros(10)
    gs = np.zeros(10)
    assert find_grasp_events(ga, gs) == (None, None, None)


def test_build_frame_weight_table_segments():
    ga, gs = _toy_episode()
    n = len(ga)
    weights, segments = build_frame_weight_table(
        np.zeros(n, dtype=int), np.arange(n), ga, gs,
        ACTION_DIM, GRIPPER_DIM,
        approach_frames=50, approach_weight=3.0,
        postgrasp_weight=2.0, postgrasp_tail=30)
    # 寄せ最終＋掴み区間は [60-50, 80] = [10, 80]
    assert segments[10] == SEGMENT_APPROACH
    assert segments[80] == SEGMENT_APPROACH
    assert segments[9] == SEGMENT_OTHER
    # アーム次元だけ 3 倍、グリッパ次元は 1 のまま
    assert weights[50, 0] == 3.0
    assert weights[50, GRIPPER_DIM] == 1.0
    # 掴んだ後区間は (80, 100+30] で末尾までに制限され、全次元 2 倍
    assert segments[81] == SEGMENT_POSTGRASP
    assert segments[n - 1] == SEGMENT_POSTGRASP
    assert weights[90, 0] == 2.0
    assert weights[90, GRIPPER_DIM] == 2.0
    # 区間の外は重み 1
    assert np.all(weights[0] == 1.0)


def test_build_frame_weight_table_no_grasp():
    n = 20
    weights, segments = build_frame_weight_table(
        np.zeros(n, dtype=int), np.arange(n), np.zeros(n),
        np.zeros(n), ACTION_DIM, GRIPPER_DIM)
    assert np.all(weights == 1.0)
    assert np.all(segments == SEGMENT_OTHER)


def test_chunk_slice_pads_with_fill():
    table = np.arange(10, dtype=float).reshape(5, 2)
    out = chunk_slice(table, 3, 4, 1.0)
    assert out.shape == (4, 2)
    assert np.array_equal(out[0], table[3])
    assert np.array_equal(out[1], table[4])
    assert np.all(out[2:] == 1.0)
