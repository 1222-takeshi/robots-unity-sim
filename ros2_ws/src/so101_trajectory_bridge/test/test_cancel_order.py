"""Exercise cancellation at deterministic points in the bridge callbacks."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip('rclpy')
fjt = pytest.importorskip('control_msgs.action').FollowJointTrajectory

from rclpy.action import CancelResponse  # noqa: E402
from so101_trajectory_bridge import bridge_node  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402
from unique_identifier_msgs.msg import UUID  # noqa: E402


class Goal:
    def __init__(self, number, joint='shoulder_pan'):
        self.goal_id = UUID(uuid=[number] * 16)
        self.request = fjt.Goal(trajectory=JointTrajectory(
            joint_names=[joint],
            points=[JointTrajectoryPoint(positions=[0.0])],
        ))
        self.is_cancel_requested = False
        self.transitions = []
        self.publish_feedback = Mock()

    @property
    def is_active(self):
        return not self.transitions

    def canceled(self):
        assert self.is_cancel_requested
        self.transitions.append('canceled')

    def abort(self):
        self.transitions.append('aborted')

    def succeed(self):
        self.transitions.append('succeeded')


@pytest.fixture
def bridge(monkeypatch):
    rclpy.init()
    monkeypatch.setattr(bridge_node, 'ActionServer', Mock())
    node = bridge_node.TrajectoryBridge()
    node._current = Mock(return_value=0.0)
    node._publish_command = Mock()
    clock = SimpleNamespace(monotonic=Mock(return_value=0.0), sleep=Mock())
    monkeypatch.setattr(bridge_node, 'time', clock)
    try:
        yield node, clock
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('at, expected_commands', [
    ('before worker', 0), ('interpolation', 0), ('between commands', 1),
    ('success', 2), ('abort', 0),
])
def test_cancel_wins_before_publication_or_terminal(bridge, monkeypatch, at, expected_commands):
    node, clock = bridge
    goal = Goal(1)

    def accept_cancel():
        assert node._on_cancel(goal) == CancelResponse.ACCEPT
        assert node._on_cancel(goal) == CancelResponse.ACCEPT
        assert goal.is_active
        goal.is_cancel_requested = True
        node._finish_action_callback()

    if at == 'before worker':
        accept_cancel()
    elif at == 'interpolation':
        interpolate = bridge_node.interpolate

        def cancel_then_interpolate(*args):
            accept_cancel()
            return interpolate(*args)

        monkeypatch.setattr(bridge_node, 'interpolate', cancel_then_interpolate)
    elif at == 'between commands':
        clock.sleep.side_effect = lambda _: accept_cancel()
    else:
        execute_locked = node._execute_locked
        clock.monotonic.side_effect = [0.0, 20.0] if at == 'abort' else [0.0, 0.0, 1.0]

        def cancel_at_terminal(*args):
            terminal = execute_locked(*args)
            accept_cancel()
            return terminal

        monkeypatch.setattr(node, '_execute_locked', cancel_at_terminal)

    assert node._execute(goal).error_code == fjt.Result.SUCCESSFUL
    assert goal.transitions == ['canceled']
    assert node._publish_command.call_count == expected_commands
    assert node._on_cancel(goal) == CancelResponse.REJECT
    assert not node._cancel_pending
    assert not node._exec_lock.locked()


def test_cancel_for_competing_goal_does_not_stop_owner(bridge):
    node, clock = bridge
    owner, competing, fresh = Goal(1), Goal(1, 'gripper'), Goal(3)

    def run_competing(_):
        clock.sleep.side_effect = None
        assert node._on_cancel(competing) == CancelResponse.ACCEPT
        assert node._exec_lock.locked()

    clock.monotonic.side_effect = [0.0, 0.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0]
    clock.sleep.side_effect = run_competing
    node._execute(owner)
    assert node._on_cancel(owner) == CancelResponse.REJECT
    assert id(competing) in node._cancel_pending
    competing.is_cancel_requested = True
    node._finish_action_callback()
    assert node._execute(competing).error_code == fjt.Result.SUCCESSFUL
    node._execute(fresh)
    assert owner.transitions == fresh.transitions == ['succeeded']
    assert competing.transitions == ['canceled']
    assert node._publish_command.call_count == 4
    assert not node._cancel_pending
    assert not node._exec_lock.locked()
