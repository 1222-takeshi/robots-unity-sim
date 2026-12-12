"""修正データ収集の引き継ぎ判定（純粋関数）の単体テスト。

torch / lerobot は読まない（CI の pytest 環境に無いため）。
"""

import pytest

from so101_rl_env.collect_corrections import (early_close_detected,
                                              next_gripper_value)
from so101_rl_env.env import MAX_STEP_RAD
from so101_rl_env.pickplace import GRIPPER_CLOSED_THRESH

LOWER = -0.2
UPPER = 1.7


def test_next_gripper_value_adds_action():
    value = next_gripper_value(0.5, 0.01, LOWER, UPPER)
    assert value == pytest.approx(0.51)


@pytest.mark.parametrize('action, expected', [
    (1.0, 0.5 + MAX_STEP_RAD),
    (-1.0, 0.5 - MAX_STEP_RAD),
])
def test_next_gripper_value_clips_action(action, expected):
    value = next_gripper_value(0.5, action, LOWER, UPPER)
    assert value == pytest.approx(expected)


def test_next_gripper_value_clamps_to_joint_range():
    assert next_gripper_value(1.69, 0.04, LOWER, UPPER) == UPPER
    assert next_gripper_value(-0.19, -0.04, LOWER, UPPER) == LOWER


def test_early_close_on_upward_crossing():
    assert early_close_detected(0.78, 0.04, LOWER, UPPER)
    assert not early_close_detected(0.70, 0.04, LOWER, UPPER)


def test_early_close_exactly_at_threshold():
    # 次の値がしきい値ちょうどなら跨いだとみなす。
    start = GRIPPER_CLOSED_THRESH - 0.02
    action = GRIPPER_CLOSED_THRESH - start
    assert next_gripper_value(
        start, action, LOWER, UPPER) == GRIPPER_CLOSED_THRESH
    assert early_close_detected(start, action, LOWER, UPPER)
    # 現在値がしきい値ちょうどなら、すでに閉じている。
    assert not early_close_detected(
        GRIPPER_CLOSED_THRESH, 0.04, LOWER, UPPER)


def test_early_close_ignores_already_closed():
    assert not early_close_detected(0.9, 0.04, LOWER, UPPER)


def test_early_close_ignores_downward_crossing():
    assert not early_close_detected(0.81, -0.04, LOWER, UPPER)


def test_early_close_uses_clipped_next_value():
    # 大きい行動でも切り取り後の値で判定する。
    assert not early_close_detected(0.70, 1.0, LOWER, UPPER)
    # 関節範囲の上限がしきい値未満なら跨がない。
    assert not early_close_detected(0.78, 0.04, LOWER, 0.79)


def test_early_close_custom_threshold():
    assert early_close_detected(0.49, 0.02, LOWER, UPPER, threshold=0.5)
