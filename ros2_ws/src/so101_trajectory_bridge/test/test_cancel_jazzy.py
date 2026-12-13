"""Exercise action protocol ordering with the installed rclpy executor."""

from threading import Event, Thread
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip('rclpy')
fjt = pytest.importorskip('control_msgs.action').FollowJointTrajectory

from action_msgs.msg import GoalStatus  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.action.server import GoalEvent, ServerGoalHandle  # noqa: E402
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor  # noqa: E402
from rclpy.impl.implementation_singleton import rclpy_implementation  # noqa: E402
from so101_trajectory_bridge.bridge_node import TrajectoryBridge  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402
from unique_identifier_msgs.msg import UUID  # noqa: E402

TEST_WAIT = 5.0


@pytest.fixture
def wire_bridge(request):
    rclpy.init(args=[])
    bridge = TrajectoryBridge()
    bridge._current = Mock(return_value=0.0)
    bridge._publish_command = Mock()
    server = MultiThreadedExecutor(num_threads=getattr(request, 'param', 2))
    server.add_node(bridge)
    thread = Thread(target=server.spin)
    thread.start()
    node = rclpy.create_node('cancel_order_test')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    arm = ActionClient(node, fjt, '/arm_controller/follow_joint_trajectory')
    gripper = ActionClient(node, fjt, '/gripper_controller/follow_joint_trajectory')
    clients = {'shoulder_pan': arm, 'gripper': gripper}

    def wait(future):
        executor.spin_until_future_complete(future, timeout_sec=TEST_WAIT)
        assert future.done(), 'action response timed out'
        return future.result()

    def send(joint='shoulder_pan', *, goal_id=None):
        client = clients[joint]
        assert client.wait_for_server(timeout_sec=TEST_WAIT)
        goal = fjt.Goal(trajectory=JointTrajectory(
            joint_names=[joint], points=[JointTrajectoryPoint(positions=[0.0])]))
        handle = wait(client.send_goal_async(goal, goal_uuid=goal_id))
        assert handle.accepted
        return handle

    try:
        yield bridge, send, wait
    finally:
        bridge.stop_execution()
        server.shutdown()
        thread.join(TEST_WAIT)
        assert not thread.is_alive()
        executor.shutdown()
        node.destroy_node()
        bridge.destroy_node()
        rclpy.try_shutdown()


def test_cancel_submitted_between_acceptance_and_execute_transition(wire_bridge, monkeypatch):
    bridge, send, wait = wire_bridge
    entered, allow_transition, allow_worker = Event(), Event(), Event()
    executing = ServerGoalHandle.executing
    execute_locked = bridge._execute_locked

    def pause_transition(handle):
        entered.set()
        assert allow_transition.wait(TEST_WAIT)
        executing(handle)

    def pause_worker(*args):
        assert allow_worker.wait(TEST_WAIT)
        return execute_locked(*args)

    monkeypatch.setattr(ServerGoalHandle, 'executing', pause_transition)
    monkeypatch.setattr(bridge, '_execute_locked', pause_worker)

    try:
        goal = send()
        assert entered.wait(TEST_WAIT)
        cancel = goal.cancel_goal_async()
        # Action callbacks cannot enter while Jazzy is scheduling execution.
        assert all(not server.callback_group.can_execute(server) for server in bridge._servers)
        assert not cancel.done()
        allow_transition.set()
        acknowledgment = wait(cancel)
        assert [info.goal_id for info in acknowledgment.goals_canceling] == [goal.goal_id]
    finally:
        allow_transition.set()
        allow_worker.set()

    assert wait(goal.get_result_async()).status == GoalStatus.STATUS_CANCELED
    bridge._publish_command.assert_not_called()


@pytest.mark.parametrize('wire_bridge', [3], indirect=True)
def test_same_uuid_on_both_endpoints(wire_bridge):
    bridge, send, wait = wire_bridge
    arm_command, allow_gripper = Event(), Event()
    bridge._current.return_value = None
    bridge._publish_command.side_effect = lambda target: arm_command.set()

    def pause_gripper(handle):
        # Keep both accepted goals live. The third test worker handles protocol callbacks.
        assert allow_gripper.wait(TEST_WAIT)
        return bridge._execute(handle)

    bridge._servers[1].register_execute_callback(pause_gripper)
    shared_id = UUID(uuid=[42] * 16)
    try:
        arm = send(goal_id=shared_id)
        assert arm_command.wait(TEST_WAIT)
        gripper = send('gripper', goal_id=shared_id)
        assert [info.goal_id for info in wait(gripper.cancel_goal_async()).goals_canceling] == [
            shared_id]
        arm_command.clear()
        assert arm_command.wait(TEST_WAIT)
    finally:
        allow_gripper.set()

    assert wait(gripper.get_result_async()).status == GoalStatus.STATUS_CANCELED
    assert wait(arm.cancel_goal_async()).goals_canceling
    assert wait(arm.get_result_async()).status == GoalStatus.STATUS_CANCELED


@pytest.mark.parametrize('shutdown', [False, True])
def test_cancel_handoff_releases_ownership(wire_bridge, monkeypatch, shutdown):
    bridge, send, wait = wire_bridge
    published, waiting, release_transition, worker_finished = (Event() for _ in range(4))
    bridge._current.return_value = None
    bridge._publish_command.side_effect = lambda target: published.set()
    update_state = ServerGoalHandle._update_state
    wait_for = bridge._lifecycle_lock.wait_for

    def delay_failed_cancel(handle, event):
        if event == GoalEvent.CANCEL_GOAL:
            assert release_transition.wait(TEST_WAIT)
            raise rclpy_implementation.RCLError('injected cancel transition failure')
        return update_state(handle, event)

    def observe_handoff(*args):
        waiting.set()
        return wait_for(*args)

    def observe_worker(handle):
        try:
            return bridge._execute(handle)
        finally:
            worker_finished.set()

    bridge._servers[0].register_execute_callback(observe_worker)
    monkeypatch.setattr(ServerGoalHandle, '_update_state', delay_failed_cancel)
    monkeypatch.setattr(bridge._lifecycle_lock, 'wait_for', observe_handoff)
    try:
        arm = send()
        assert published.wait(TEST_WAIT)
        cancel = arm.cancel_goal_async()
        assert waiting.wait(TEST_WAIT)
        assert not bridge._exec_lock.locked()
        command_count = bridge._publish_command.call_count
        if shutdown:
            bridge.stop_execution()
            assert worker_finished.wait(TEST_WAIT)
    finally:
        release_transition.set()

    assert not wait(cancel).goals_canceling
    response = wait(arm.get_result_async())
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.error_string == ('bridge shutting down' if shutdown
                                            else 'cancel transition failed')
    assert bridge._publish_command.call_count == command_count
    if not shutdown:
        bridge._current.return_value = 0.0
        assert wait(send('gripper').get_result_async()).status == GoalStatus.STATUS_SUCCEEDED
