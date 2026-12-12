"""行動の絶対関節角化（第19ラウンド段階B）の単体テスト。

torch / lerobot は読まない（CI の pytest 環境に無いため）。
対象は act_common の純粋関数（変換・統計・行の取り出し・実行側
の差分変換）と、環境での再生の等価性（絶対行動から導いた増分
列が、記録された増分列と同じ軌道を再現すること）。
"""

import numpy as np

from so101_rl_env.act_common import (absolute_action_table,
                                     absolute_chunk_rows,
                                     delta_from_absolute,
                                     episode_last_rows, feature_stats)
from so101_rl_env.env import MAX_STEP_RAD
from so101_rl_env.pickplace import PickPlaceEnv


def test_absolute_action_table_roundtrip():
    rng = np.random.default_rng(20261201)
    states = rng.uniform(-1.5, 1.5, size=(200, 6))
    actions = rng.uniform(-MAX_STEP_RAD, MAX_STEP_RAD, size=(200, 6))
    table = absolute_action_table(states, actions)
    np.testing.assert_allclose(table, states + actions, atol=0.0)
    # 往復変換: 絶対行動 − 観測関節状態 ＝ 元の増分
    np.testing.assert_allclose(table - states, actions, atol=1e-12)


def test_feature_stats_values_and_shapes():
    values = np.array([[0.0, 1.0], [2.0, 3.0], [4.0, 5.0]])
    stats = feature_stats(values)
    np.testing.assert_array_equal(stats['min'], [0.0, 1.0])
    np.testing.assert_array_equal(stats['max'], [4.0, 5.0])
    np.testing.assert_allclose(stats['mean'], [2.0, 3.0])
    np.testing.assert_allclose(
        stats['std'], [np.std([0.0, 2.0, 4.0]), np.std([1.0, 3.0, 5.0])])
    np.testing.assert_allclose(stats['q01'], np.quantile(
        values, 0.01, axis=0))
    np.testing.assert_allclose(stats['q99'], np.quantile(
        values, 0.99, axis=0))
    np.testing.assert_array_equal(stats['count'], [3])


def test_absolute_chunk_rows_clamps_to_episode_end():
    rows = absolute_chunk_rows(start=8, chunk_len=5, last_row=10)
    np.testing.assert_array_equal(rows, [8, 9, 10, 10, 10])
    rows = absolute_chunk_rows(start=0, chunk_len=3, last_row=10)
    np.testing.assert_array_equal(rows, [0, 1, 2])


def test_episode_last_rows():
    last = episode_last_rows([0, 0, 1, 1, 1, 2])
    assert last == {0: 1, 1: 4, 2: 5}


def test_delta_from_absolute():
    target = np.array([0.5, -0.2, 0.1, 0.0, 0.3, 0.9])
    q = np.array([0.4, -0.25, 0.1, 0.05, 0.3, 0.2])
    np.testing.assert_allclose(delta_from_absolute(target, q),
                               target - q)


def test_env_replay_equivalence_with_absolute_actions():
    """絶対行動から導いた増分列が、増分列そのものと同じ軌道になる。"""
    task = {'block_pos': np.array([0.2, 0.05, 0.02]), 'color': 'blue'}
    rng = np.random.default_rng(20261202)
    env = PickPlaceEnv()
    env.reset(task)
    states = []
    increments = []
    qs_after = []
    for _ in range(300):
        inc = rng.uniform(-0.9 * MAX_STEP_RAD, 0.9 * MAX_STEP_RAD,
                          size=6)
        states.append(env.q.copy())
        increments.append(inc)
        _, terminated, truncated, _ = env.step(inc)
        qs_after.append(env.q.copy())
        if terminated or truncated:
            break
    final_object_pos = env.object_pos.copy()
    final_attached = bool(env.attached)

    env.reset(task)
    for state, inc in zip(states, increments):
        absolute = np.asarray(state, dtype=float) + inc
        _, terminated, truncated, _ = env.step(
            delta_from_absolute(absolute, env.q))
    np.testing.assert_allclose(env.q, qs_after[-1], atol=1e-9)
    np.testing.assert_allclose(env.object_pos, final_object_pos,
                               atol=1e-9)
    assert bool(env.attached) == final_attached
