from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from test_verify_cli import verify_moveit as app
from rclpy.task import Future
from trajectory_msgs.msg import JointTrajectoryPoint


class Clock:
    def __init__(self):
        self.now = 0.0
        self.completions = []
        self.overrun = 0.0

    def spin(self, node, timeout_sec):
        assert 0 < timeout_sec <= app.STOP_POLL_S
        wake = self.now + timeout_sec
        self.advance(wake + self.overrun if wake == 1.0 else wake)

    def advance(self, end):
        self.completions.sort(key=lambda item: item[0])
        while self.completions and self.completions[0][0] <= end:
            when, finish = self.completions.pop(0)
            self.now = max(self.now, when)
            finish()
        self.now = end

    def future(self, when, value=None, *, error=None):
        future = Future()
        self.completions.append((when, lambda: future.set_result(value) if error is None
                                 else future.set_exception(error)))
        self.advance(self.now)
        return future


@pytest.fixture
def setup(monkeypatch):
    clock = Clock()
    clients = {}

    def client(node, action, endpoint):
        clients[endpoint] = Mock(action=action)
        return clients[endpoint]

    monkeypatch.setattr(app, 'ActionClient', client)
    monkeypatch.setattr(app, 'time', NS(monotonic=lambda: clock.now))
    monkeypatch.setattr(app.rclpy, 'spin_once', clock.spin)
    app.rclpy.init()
    nodes = []

    def verifier(bound=1.0, stop_at=float('inf')):
        node = app.Verifier(bound, lambda: clock.now >= stop_at)
        nodes.append(node)
        node.get_logger = Mock(return_value=Mock())
        node.wait_ready = lambda: True
        return node

    yield clock, clients, verifier
    for node in nodes:
        node.destroy_node()
    app.rclpy.shutdown()


def configure_goal(clock, client, *, accept_at=0.2, result_at=0.5,
                   status=app.GoalStatus.STATUS_SUCCEEDED,
                   ack_at=0.3, match=True, accepted=True, error=None):
    payload = NS(error_code=0)
    handle = NS(accepted=accepted, get_result_async=Mock(), cancel_goal_async=Mock())
    handle.get_result_async.return_value = clock.future(
        result_at, NS(status=status, result=payload), error=error)

    def send(goal, *, goal_uuid):
        handle.goal_id = goal_uuid
        reply = NS(goals_canceling=[NS(goal_id=goal_uuid)] if match else [])
        handle.cancel_goal_async.return_value = clock.future(ack_at, reply)
        return clock.future(accept_at, handle)

    client.send_goal_async.side_effect = send
    return handle


@pytest.mark.parametrize('group', ['arm', 'gripper'])
@pytest.mark.parametrize('ack_at', [0.3, 0.8])
def test_pending_stop_and_cancel_reply_order(setup, group, ack_at):
    clock, clients, verifier = setup
    node = verifier(stop_at=0.1)
    client = clients[f'/{group}_controller/follow_joint_trajectory']
    handle = configure_goal(clock, client, status=app.GoalStatus.STATUS_CANCELED, ack_at=ack_at)
    assert node.execute(app.FollowJointTrajectory.Goal().trajectory, group) == (False, 'CANCELED')
    assert clock.now == pytest.approx(max(ack_at, 0.5), abs=0.05)
    assert node.end_sequence
    assert client.action is app.FollowJointTrajectory
    handle.get_result_async.assert_called_once()
    handle.cancel_goal_async.assert_called_once()
    logs = [call.args[0] for call in node.get_logger().info.call_args_list]
    uuid = bytes(handle.goal_id.uuid).hex()
    assert sum(uuid in line for line in logs) == 2
    assert ('acknowledged=True' in logs[0]) == (ack_at < 0.5)


@pytest.mark.parametrize('options, stopped, expected', [
    ({'accepted': False}, False, 'execute goal rejected'),
    ({'accept_at': 1.1}, True, 'result unknown'),
    ({'accept_at': 1.0}, False, 'result unknown'),
    ({'result_at': 1.0, 'ack_at': 0.9}, True, 'result unknown'),
    ({'result_at': 1.1, 'match': False}, True, 'result unknown'),
    ({'error': RuntimeError('result transport failed')}, False, 'result unknown'),
    ({'error': RuntimeError('result transport failed')}, True, 'result unknown'),
    ({'status': app.GoalStatus.STATUS_UNKNOWN}, False, 'result unknown'),
    ({'status': app.GoalStatus.STATUS_CANCELING}, True, 'result unknown'),
    ({'result_at': 0.9, 'match': False}, True, 'SUCCEEDED'),
    ({'status': app.GoalStatus.STATUS_ABORTED}, True, 'ABORTED'),
])
def test_execution_outcomes(setup, options, stopped, expected):
    clock, clients, verifier = setup
    node = verifier(stop_at=0.1 if stopped else float('inf'))
    client = clients['/arm_controller/follow_joint_trajectory']
    handle = configure_goal(clock, client, **options)
    client.server_is_ready.return_value = False  # Loss after readiness
    assert node.execute(app.FollowJointTrajectory.Goal().trajectory, 'arm') == (
        expected == 'SUCCEEDED', expected)
    if expected == 'result unknown':
        assert node.end_sequence
        assert clock.now == 1.0
        clock.advance(2.0)
        assert node.end_sequence
    canceled = stopped and options.get('accept_at', 0) < 1 and options.get('accepted', True)
    assert handle.cancel_goal_async.call_count == int(canceled)


def plan_response(group='arm', *, multi=False, names=None):
    trajectory = app.FollowJointTrajectory.Goal().trajectory
    trajectory.joint_names = names if names is not None else sorted(app.CONTROLLER_JOINTS[group])
    trajectory.points = [JointTrajectoryPoint(positions=[0.0] * len(trajectory.joint_names))]
    robot_trajectory = NS(joint_trajectory=trajectory,
                          multi_dof_joint_trajectory=NS(joint_names=[], points=[1] if multi else []))
    return NS(motion_plan_response=NS(error_code=NS(val=1), trajectory=robot_trajectory))


@pytest.mark.parametrize('group,names,multi,valid', [
    ('arm', ['shoulder_pan'], False, True),
    ('gripper', ['gripper'], False, True),
    ('arm', ['gripper'], False, False),
    ('arm', ['shoulder_pan', 'gripper'], False, False),
    ('arm', ['shoulder_pan', 'shoulder_pan'], False, False),
    ('arm', ['shoulder_pan'], True, False),
    ('gripper', [], False, False),
])
def test_plan_routing(setup, group, names, multi, valid):
    clock, _, verifier = setup
    node = verifier()
    node.plan_cli = Mock(call_async=lambda req: clock.future(
        0.2, plan_response(group, names=names, multi=multi)))
    trajectory, _ = node.plan(group, {})
    assert (trajectory is not None) == valid


@pytest.mark.parametrize('when', [0.999, 1.0, 1.001])
def test_planning_completion_during_spin_overrun(setup, when):
    clock, _, verifier = setup
    clock.overrun = 0.002
    node = verifier()
    node.plan_cli = Mock(call_async=lambda req: clock.future(when, plan_response()))
    trajectory, message = node.plan('arm', {})
    assert clock.now == pytest.approx(1.002)
    assert (trajectory is not None) == (when < 1.0)
    assert message == ('' if when < 1.0 else 'result unknown')


@pytest.mark.parametrize('when', [0.999, 1.0, 1.001])
def test_acceptance_completion_during_spin_overrun(setup, when):
    clock, clients, verifier = setup
    clock.overrun = 0.002
    node = verifier(stop_at=0.1)
    handle = configure_goal(clock, clients['/arm_controller/follow_joint_trajectory'],
                            accept_at=when, result_at=1.5)
    assert node.execute(app.FollowJointTrajectory.Goal().trajectory, 'arm') == (
        False, 'result unknown')
    assert clock.now == pytest.approx(1.002)
    assert handle.cancel_goal_async.call_count == int(when < 1.0)


@pytest.mark.parametrize('when', [0.999, 1.0, 1.001])
def test_terminal_completion_during_spin_overrun(setup, when):
    clock, clients, verifier = setup
    clock.overrun = 0.002
    node = verifier(stop_at=0.1)
    configure_goal(clock, clients['/arm_controller/follow_joint_trajectory'],
                   result_at=when, status=app.GoalStatus.STATUS_CANCELED)
    assert node.execute(app.FollowJointTrajectory.Goal().trajectory, 'arm') == (
        False, 'CANCELED' if when < 1.0 else 'result unknown')
    assert clock.now == pytest.approx(1.002)


@pytest.mark.parametrize('phase', ['planning', 'execution'])
def test_unknown_printed_once_without_retry(setup, capsys, phase):
    clock, clients, verifier = setup
    node = verifier()
    # Planning finishes at 0.75 in the execution case, giving execution until 1.75.
    node.plan_cli = Mock()
    node.plan_cli.call_async.return_value = clock.future(
        0.75 if phase == 'execution' else 1.1, plan_response())
    arm = clients['/arm_controller/follow_joint_trajectory']
    configure_goal(clock, arm, accept_at=1.0, result_at=1.9)
    assert app.run(node) == 1
    assert clock.now == pytest.approx(1.75 if phase == 'execution' else 1.0, abs=0.05)
    text = capsys.readouterr().out
    assert text.count('result unknown') == 1
    assert ('EXEC FAIL' in text) == (phase == 'execution')
    assert arm.send_goal_async.call_count == (phase == 'execution')
    node.plan_cli.call_async.assert_called_once()
    clock.advance(2.0)
    assert not capsys.readouterr().out


def test_stop_before_submission(setup):
    _, clients, verifier = setup
    node = verifier(stop_at=0)
    node.plan_cli = Mock()
    assert node.plan('arm', {})[0] is None
    assert node.execute(app.FollowJointTrajectory.Goal().trajectory, 'arm')[0] is False
    assert not node.plan_cli.call_async.called
    assert not clients['/arm_controller/follow_joint_trajectory'].send_goal_async.called


def test_legacy_execute_trajectory(setup, monkeypatch):
    clock, clients, verifier = setup
    node = verifier(bound=None)
    client = clients['/execute_trajectory']
    payload = NS(error_code=NS(val=1))
    result = clock.future(0, NS(result=payload))
    client.send_goal_async.return_value = clock.future(
        0, NS(accepted=True, get_result_async=lambda: result))
    spin = Mock()
    monkeypatch.setattr(app.rclpy, 'spin_until_future_complete', spin)
    assert node.execute(app.FollowJointTrajectory.Goal().trajectory) == (True, 'execute error_code=1')
    assert isinstance(client.send_goal_async.call_args.args[0], app.ExecuteTrajectory.Goal)
    assert [call.kwargs['timeout_sec'] for call in spin.call_args_list] == [10.0, 120.0]


@pytest.mark.parametrize('teardown_error', [None, 'destroy', 'shutdown'])
def test_legacy_summary_follows_cleanup(monkeypatch, capsys, teardown_error):
    monkeypatch.setattr(app.sys, 'argv', ['verify_moveit.py'])
    node = Mock()

    def cleanup(step):
        assert 'VERIFY_RESULT' not in capsys.readouterr().out
        if step == teardown_error:
            raise RuntimeError(step)

    init = Mock()
    monkeypatch.setattr(app.rclpy, 'init', init)
    monkeypatch.setattr(app.rclpy, 'shutdown', lambda: cleanup('shutdown'))
    monkeypatch.setattr(app, 'Verifier', Mock(return_value=node))
    monkeypatch.setattr(app, 'run', Mock(return_value=0))
    node.destroy_node.side_effect = lambda: cleanup('destroy')
    if teardown_error:
        with pytest.raises(RuntimeError, match=teardown_error):
            app.main()
        assert not capsys.readouterr().out
    else:
        assert app.main() == 0
        assert capsys.readouterr().out == 'VERIFY_RESULT PASS\n'
    init.assert_called_once_with(args=['verify_moveit.py'], signal_handler_options=None)
