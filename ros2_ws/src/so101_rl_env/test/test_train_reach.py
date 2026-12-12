"""学習率の予定表（train_reach の純粋関数）の単体テスト。

stable-baselines3 等の重い依存は読まない（train_reach のモジュール
レベルの import は標準ライブラリのみ）。
"""

from so101_rl_env.train_reach import (INITIAL_LEARNING_RATE,
                                      linear_lr_schedule)


def test_linear_lr_schedule_endpoints():
    schedule = linear_lr_schedule(3e-4)
    assert schedule(1.0) == 3e-4
    assert schedule(0.0) == 0.0


def test_linear_lr_schedule_decreases_linearly():
    schedule = linear_lr_schedule(3e-4)
    assert schedule(0.5) == 3e-4 * 0.5
    assert schedule(0.75) > schedule(0.5) > schedule(0.25)


def test_initial_learning_rate_matches_registration():
    # 事前登録（docs/so101/rl_training.md）の初期学習率 3e-4 と一致する。
    assert INITIAL_LEARNING_RATE == 3e-4
