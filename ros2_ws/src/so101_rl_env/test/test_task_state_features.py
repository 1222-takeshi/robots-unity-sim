"""タスク状態特徴（第19ラウンド段階D）の単体テスト。

torch / lerobot は読まない（CI の pytest 環境に無いため）。
対象は act_common の純粋関数（付着の再導出・経過・特徴テーブル・
形からの要否判定）と、実行側の追跡器・環境からの特徴づくり。
"""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from so101_rl_env.act_common import (DATASET_OBJECT_KEY, GRIPPER_DIM,
                                     STATE_KEY, GraspElapsedTracker,
                                     build_task_state_table,
                                     derive_attached, env_mode_from_shape,
                                     extended_env_table,
                                     grasp_elapsed, object_state,
                                     place_relative_vector,
                                     policy_observation,
                                     task_state_features)
from so101_rl_env.pickplace import ZONES, PickPlaceEnv


def test_derive_attached_grasp_and_release():
    grip = [0.0, 0.4, 0.79, 0.84, 0.9, 0.9, 0.5, 0.19, 0.0]
    dist = [0.01] * len(grip)
    att = derive_attached(grip, dist)
    np.testing.assert_array_equal(
        att, [False, False, False, True, True, True, True,
              False, False])


def test_derive_attached_failed_grasp_when_too_far():
    grip = [0.0, 0.79, 0.84, 0.9, 0.9]
    dist = [0.05] * len(grip)
    att = derive_attached(grip, dist)
    np.testing.assert_array_equal(att, [False] * len(grip))


def test_derive_attached_no_upward_crossing():
    # 最初から閉じている（上向きの跨ぎが無い）場合は付着しない
    grip = [0.9, 0.9, 0.9]
    dist = [0.01] * len(grip)
    np.testing.assert_array_equal(
        derive_attached(grip, dist), [False] * len(grip))
    # しきい値未満のままでは付着しない
    grip = [0.0, 0.5, 0.79]
    np.testing.assert_array_equal(
        derive_attached(grip, [0.01] * 3), [False] * 3)


def test_derive_attached_regrasp_after_release():
    grip = [0.0, 0.84, 0.9, 0.19, 0.0, 0.84, 0.9]
    dist = [0.01] * len(grip)
    att = derive_attached(grip, dist)
    np.testing.assert_array_equal(
        att, [False, True, True, False, False, True, True])


def test_grasp_elapsed_counts_and_caps():
    att = np.array([False, False, True, True, False, False])
    ela = grasp_elapsed(att, cap_steps=2)
    np.testing.assert_allclose(ela, [0.0, 0.0, 0.0, 0.5, 1.0, 1.0])
    # 離した後も数え続け、0 へ戻らない
    att = np.array([True, False, False])
    np.testing.assert_allclose(
        grasp_elapsed(att, cap_steps=200), [0.0, 1 / 200, 2 / 200])
    # 掴まないエピソードはすべて 0
    np.testing.assert_allclose(
        grasp_elapsed(np.zeros(4, dtype=bool)), np.zeros(4))


def test_tracker_matches_grasp_elapsed():
    att = [False, True, True, False, False, True, True]
    tracker = GraspElapsedTracker(cap_steps=3)
    values = [tracker.observe(a) for a in att]
    np.testing.assert_allclose(values, grasp_elapsed(
        np.array(att), cap_steps=3))
    tracker.reset()
    assert tracker.observe(False) == 0.0


def _table_inputs():
    # エピソード0: 赤、4フレーム。t=2 で掴み成立
    # エピソード1: 青、3フレーム。掴まない
    ep = np.array([0, 0, 0, 0, 1, 1, 1])
    fi = np.array([0, 1, 2, 3, 0, 1, 2])
    grip = np.array([0.0, 0.79, 0.84, 0.9, 0.0, 0.0, 0.0])
    obj = np.zeros((7, 10))
    obj[0:4, 0:3] = [0.30, 0.0, 0.02]
    obj[0:4, 3] = 1.0            # 赤の one-hot
    obj[0:4, 7:10] = [0.01, 0.0, 0.0]
    obj[4:7, 0:3] = [0.25, 0.1, 0.02]
    obj[4:7, 5] = 1.0            # 青の one-hot
    obj[4:7, 7:10] = [0.02, 0.0, 0.0]
    return ep, fi, grip, obj


def test_build_task_state_table():
    ep, fi, grip, obj = _table_inputs()
    table = build_task_state_table(ep, fi, grip, obj)
    assert table.shape == (7, 5)
    # 置き場への相対ベクトル（色ごとの ZONES − 対象物位置）
    np.testing.assert_allclose(
        table[0, 0:3], ZONES['red'] - np.array([0.30, 0.0, 0.02]))
    np.testing.assert_allclose(
        table[4, 0:3], ZONES['blue'] - np.array([0.25, 0.1, 0.02]))
    # 保持フラグと経過
    np.testing.assert_array_equal(table[0:4, 3], [0.0, 0.0, 1.0, 1.0])
    np.testing.assert_allclose(table[0:4, 4], [0.0, 0.0, 0.0, 1 / 200])
    np.testing.assert_array_equal(table[4:7, 3], [0.0, 0.0, 0.0])
    np.testing.assert_array_equal(table[4:7, 4], [0.0, 0.0, 0.0])


def test_build_task_state_table_drop_place():
    inputs = _table_inputs()
    reduced = build_task_state_table(*inputs, drop_place=True)
    assert reduced.shape == (len(inputs[0]), 2)
    np.testing.assert_array_equal(reduced, build_task_state_table(*inputs)[:, 3:5])


def test_build_task_state_table_uses_recorded_zone_color():
    ep, fi, grip, obj = _table_inputs()
    base = build_task_state_table(ep, fi, grip, obj)
    # エピソード0は指定置き場あり、エピソード1は記録なし（色を使う）。
    table = build_task_state_table(
        ep, fi, grip, obj,
        episodes=[{'color': 'red', 'zone_color': 'yellow'},
                  {'color': 'blue'}])
    np.testing.assert_allclose(
        table[0:4, 0:3], ZONES['yellow'] - obj[0:4, 0:3])
    np.testing.assert_array_equal(table[4:7], base[4:7])
    np.testing.assert_array_equal(table[:, 3:5], base[:, 3:5])
    np.testing.assert_array_equal(
        build_task_state_table(ep, fi, grip, obj,
                               episodes=[{'color': 'red'}]), base)
    with pytest.raises(ValueError):
        build_task_state_table(ep, fi, grip, obj,
                               episodes=[{'zone_color': 'yellow'}])


def test_extended_env_table_reads_episode_records(tmp_path):
    ep, fi, grip, obj = _table_inputs()
    state = np.zeros((len(ep), GRIPPER_DIM + 1))
    state[:, GRIPPER_DIM] = grip
    (tmp_path / 'collection_summary.json').write_text(json.dumps(
        {'episodes': [{'color': 'red', 'zone_color': 'green'},
                      {'color': 'blue', 'zone_color': 'red'}]}))
    dataset = SimpleNamespace(root=tmp_path, hf_dataset={
        'episode_index': ep,
        'frame_index': fi,
        STATE_KEY: state,
        DATASET_OBJECT_KEY: obj,
    })
    table = extended_env_table(dataset)
    np.testing.assert_allclose(
        table[0:4, 10:13], ZONES['green'] - obj[0:4, 0:3])
    np.testing.assert_allclose(
        table[4:7, 10:13], ZONES['red'] - obj[4:7, 0:3])
    # 実行側（環境の指定置き場）と同じ定義になる。
    env = PickPlaceEnv()
    env.reset({'block_pos': obj[0, 0:3], 'color': 'red',
               'zone_color': 'green'})
    np.testing.assert_allclose(
        table[0, 10:13], place_relative_vector(env), atol=1e-6)


def test_extended_env_table_drop_place():
    ep, fi, grip, obj = _table_inputs()
    state = np.zeros((len(ep), GRIPPER_DIM + 1))
    state[:, GRIPPER_DIM] = grip
    dataset = SimpleNamespace(hf_dataset={
        'episode_index': ep,
        'frame_index': fi,
        STATE_KEY: state,
        DATASET_OBJECT_KEY: obj,
    })
    table = extended_env_table(dataset, drop_place=True)
    assert table.shape == (len(ep), 12)
    np.testing.assert_array_equal(table[:, :10], obj)
    np.testing.assert_array_equal(table[:, 10], [0, 0, 1, 1, 0, 0, 0])
    np.testing.assert_array_equal(table[:, 11], [0, 0, 0, 1 / 200, 0, 0, 0])


def test_env_mode_from_shape():
    assert env_mode_from_shape((7,)) == (False, False)
    assert env_mode_from_shape((10,)) == (True, False)
    assert env_mode_from_shape((12,)) == (False, True)
    assert env_mode_from_shape((15,)) == (True, True)
    with pytest.raises(ValueError):
        env_mode_from_shape((11,))


def test_env_mode_from_shape_drop_place():
    assert env_mode_from_shape((12,), drop_place=True) == (True, True)
    assert env_mode_from_shape((12,)) == (False, True)


def test_task_state_features_on_env():
    env = PickPlaceEnv()
    task = {'block_pos': np.array([0.30, 0.0, 0.02]), 'color': 'red'}
    env.reset(task)
    tracker = GraspElapsedTracker()
    feats = task_state_features(env, tracker)
    assert feats.shape == (5,)
    np.testing.assert_allclose(
        feats[0:3], ZONES['red'] - np.array([0.30, 0.0, 0.02]),
        atol=1e-6)
    assert feats[3] == 0.0
    assert feats[4] == 0.0
    # 付着した観測では保持フラグ 1、経過はその観測で 0、次の観測で進む
    env.attached = True
    feats = task_state_features(env, tracker)
    assert feats[3] == 1.0
    assert feats[4] == 0.0
    feats = task_state_features(env, tracker)
    assert feats[4] == pytest.approx(1 / 200)


def test_task_state_features_on_env_drop_place():
    env = PickPlaceEnv()
    env.reset({'block_pos': np.array([0.30, 0.0, 0.02]), 'color': 'red'})
    env.attached = True
    full_tracker = GraspElapsedTracker()
    reduced_tracker = GraspElapsedTracker()
    for tracker in (full_tracker, reduced_tracker):
        tracker.observe(True)

    full = task_state_features(env, full_tracker)
    reduced = task_state_features(env, reduced_tracker, drop_place=True)
    assert reduced.shape == (2,)
    np.testing.assert_array_equal(reduced, full[3:5])


def test_object_state_appends_task_state_at_tail():
    env = PickPlaceEnv()
    task = {'block_pos': np.array([0.30, 0.0, 0.02]), 'color': 'green'}
    env.reset(task)
    base = object_state(env, include_relative=True)
    extra = np.array([0.1, -0.2, 0.03, 1.0, 0.25], dtype=np.float32)
    extended = object_state(env, include_relative=True,
                            task_state=extra)
    assert base.shape == (10,)
    assert extended.shape == (15,)
    np.testing.assert_allclose(extended[:10], base)
    np.testing.assert_allclose(extended[10:], extra)
    obs = policy_observation(env, include_relative=True,
                             task_state=extra)
    np.testing.assert_allclose(
        obs['observation.environment_state'], extended)
