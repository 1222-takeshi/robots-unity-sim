"""実行規則を観測ベクトルと増分行動だけで検証する。"""

import numpy as np
import pytest

from so101_rl_env.act_common import GRIPPER_DIM, ExecRuleController


def observation(distance=0.01, gripper=0.0, holding=0):
    env_state = np.zeros(15, dtype=np.float32)
    env_state[3] = 1
    env_state[7] = distance
    env_state[13] = holding
    joint_state = np.zeros(6, dtype=np.float32)
    joint_state[GRIPPER_DIM] = gripper
    return env_state, joint_state


@pytest.mark.parametrize(('radius', 'distance', 'grip_delta', 'suppressed'), [
    (0.03, 0.031, 0.04, True),
    (0.03, 0.03, 0.04, False),
    (0.03, 0.02, 0.04, False),
    (0.03, 0.031, -0.04, False),
    (0.03, 0.031, 0.0, False),
    (None, 0.031, 0.04, False),
])
def test_close_gate(radius, distance, grip_delta, suppressed):
    controller = ExecRuleController(radius, False, 7, 13)
    env_state, joints = observation(distance=distance)
    action = np.full(6, 0.01)
    action[GRIPPER_DIM] = grip_delta

    assert not controller.observe(env_state, joints)
    applied = controller.apply(env_state, action)
    np.testing.assert_array_equal(applied[:GRIPPER_DIM], action[:GRIPPER_DIM])
    assert applied[GRIPPER_DIM] == (0.0 if suppressed else grip_delta)
    assert action[GRIPPER_DIM] == grip_delta
    assert controller.last_suppressed is suppressed
    assert not controller.last_intervening
    assert controller.suppressed_steps == int(suppressed)


def test_reopen_starts_on_miss_and_resumes_gate_when_open():
    controller = ExecRuleController(0.03, True, 7, 13)
    action = np.full(6, 0.03)

    assert not controller.observe(*observation(gripper=0.79))
    miss = observation(distance=0.05, gripper=0.8)
    assert controller.observe(*miss)
    applied = controller.apply(miss[0], action)
    np.testing.assert_array_equal(applied[:GRIPPER_DIM], action[:GRIPPER_DIM])
    assert applied[GRIPPER_DIM] == -0.04
    assert controller.last_intervening
    assert not controller.last_suppressed
    assert controller.activations == 1
    assert controller.intervention_steps_total == 1

    opened = observation(distance=0.05, gripper=0.2)
    assert controller.observe(*opened)
    assert controller.apply(opened[0], action)[GRIPPER_DIM] == 0
    assert not controller.last_intervening
    assert controller.last_suppressed
    assert controller.cap_hits == 0

    assert not controller.observe(*observation(gripper=0.8))
    assert controller.activations == 1

    controller.reset()
    assert controller.activations == controller.suppressed_steps == 0
    assert controller.intervention_steps_total == controller.cap_hits == 0
    assert not controller.last_suppressed
    assert not controller.last_intervening
    assert not controller.observe(*observation(gripper=0.8))
    assert not controller.observe(*observation(gripper=0.79))
    assert controller.observe(*observation(gripper=0.8))


def test_reopen_requires_crossing_with_no_object_held():
    controller = ExecRuleController(None, True, 7, 13)
    assert not controller.observe(*observation(gripper=0.79))
    assert not controller.observe(*observation(gripper=0.8, holding=1))
    assert not controller.observe(*observation(gripper=0.81))
    assert controller.activations == 0


def test_reopen_stops_at_100_overrides():
    controller = ExecRuleController(None, True, 7, 13)
    env_state, joints = observation(gripper=0.85)
    action = np.full(6, 0.01)
    assert not controller.observe(*observation(gripper=0.79))
    assert controller.observe(env_state, joints)

    for step in range(100):
        if step:
            assert not controller.observe(env_state, joints)
        assert controller.apply(env_state, action)[GRIPPER_DIM] == -0.04
        assert controller.last_intervening
    assert controller.cap_hits == 0
    assert controller.intervention_steps_total == 100

    assert controller.observe(env_state, joints)
    assert controller.apply(env_state, action) is action
    assert not controller.last_intervening
    assert controller.cap_hits == 1
    assert not controller.observe(env_state, joints)
