"""Exercise main's cleanup with a live or already stopped rclpy context."""

from unittest.mock import Mock, call

import pytest


@pytest.mark.parametrize('context_already_shutdown', [False, True])
def test_main_shuts_down_context(monkeypatch, context_already_shutdown):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('control_msgs.action')
    from so101_trajectory_bridge import bridge_node

    context = rclpy.get_default_context()
    cleanup = Mock()
    node = cleanup.node
    executor = cleanup.executor

    def interrupt_spin():
        if context_already_shutdown:
            context.shutdown()
        raise KeyboardInterrupt

    executor.spin.side_effect = interrupt_spin
    monkeypatch.setattr(bridge_node, 'TrajectoryBridge', lambda: node)
    executor_factory = Mock(return_value=executor)
    monkeypatch.setattr(bridge_node, 'MultiThreadedExecutor', executor_factory)

    try:
        bridge_node.main(args=[])
        executor_factory.assert_called_once_with(num_threads=2)
        assert cleanup.mock_calls == [call.executor.add_node(node), call.executor.spin(),
                                      call.node.stop_execution(), call.executor.shutdown(),
                                      call.node.destroy_node()]
        assert not context.ok()
    finally:
        rclpy.try_shutdown()
