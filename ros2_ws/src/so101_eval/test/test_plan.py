"""publish する配列（名前の並び・部分関節）と、評価用の全関節の期待値が分かれていることを確かめる。"""
import os

import pytest
import yaml

from so101_eval import plan
from so101_joint_commander import joints

HERE = os.path.dirname(os.path.abspath(__file__))
NAMES_YAML = os.path.join(HERE, '..', '..', 'so101_joint_commander', 'config', 'targets_names.yaml')
LIMITS = joints.DEFAULT_LIMITS
LAST = {n: 0.0 for n in joints.JOINT_NAMES}


def _steps():
    with open(NAMES_YAML) as f:
        return {s['name']: s for s in joints.load_sequence(yaml.safe_load(f))}


def test_reversed_order_is_published_reversed():
    expected, sent, names, positions = plan.plan_step(LAST, _steps()['reversed_order'], LIMITS)
    assert names == ['gripper', 'wrist_roll', 'wrist_flex', 'elbow_flex', 'shoulder_lift', 'shoulder_pan']
    assert positions == [0.3, 0.2, 0.1, -0.1, 0.2, 0.3]
    assert set(expected) == set(joints.JOINT_NAMES)


def test_single_joint_publishes_only_that_joint_but_expects_all():
    last = dict(LAST, shoulder_pan=0.3, gripper=0.3)
    expected, sent, names, positions = plan.plan_step(last, _steps()['single_joint'], LIMITS)
    assert names == ['elbow_flex'] and positions == [0.4]
    assert set(expected) == set(joints.JOINT_NAMES)
    assert expected['shoulder_pan'] == 0.3 and expected['gripper'] == 0.3   # 送らない関節は直前の目標を保つ
    assert expected['elbow_flex'] == 0.4
    assert set(sent) == set(joints.JOINT_NAMES)


def test_unknown_name_is_published_but_not_expected():
    expected, sent, names, positions = plan.plan_step(LAST, _steps()['unknown_name_mixed'], LIMITS)
    assert names == ['foo', 'gripper'] and positions == [1.0, 0.6]
    assert 'foo' not in expected and set(expected) == set(joints.JOINT_NAMES)


def test_default_order_follows_the_joint_table():
    step = joints.load_sequence({'steps': [{'positions': {'gripper': 0.1, 'shoulder_pan': 0.2}}]})[0]
    _, _, names, positions = plan.plan_step(LAST, step, LIMITS)
    assert names == ['shoulder_pan', 'gripper'] and positions == [0.2, 0.1]


def test_clamped_unless_raw():
    over = LIMITS['gripper'][1] + 1.0
    step = joints.load_sequence({'steps': [{'positions': {'gripper': over}}]})[0]
    expected, _, names, positions = plan.plan_step(LAST, step, LIMITS)
    assert positions == [LIMITS['gripper'][1]] and expected['gripper'] == LIMITS['gripper'][1]
    raw = joints.load_sequence({'steps': [{'positions': {'gripper': over}, 'raw': True}]})[0]
    expected, _, names, positions = plan.plan_step(LAST, raw, LIMITS)
    assert positions == [pytest.approx(over)] and expected['gripper'] == LIMITS['gripper'][1]
