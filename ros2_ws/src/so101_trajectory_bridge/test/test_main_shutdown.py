"""Exercise main's cleanup with a live or already stopped rclpy context."""

from unittest.mock import Mock

import pytest


@pytest.mark.parametrize('context_already_shutdown', [False, True])
def test_main_shuts_down_context(monkeypatch, context_already_shutdown):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('control_msgs.action')
    from so101_trajectory_bridge import bridge_node

    context = rclpy.get_default_context()
    node = Mock()
    executor = Mock()

    def interrupt_spin():
        if context_already_shutdown:
            context.shutdown()
        raise KeyboardInterrupt

    executor.spin.side_effect = interrupt_spin
    monkeypatch.setattr(bridge_node, 'TrajectoryBridge', lambda: node)
    monkeypatch.setattr(bridge_node, 'MultiThreadedExecutor', lambda: executor)

    try:
        bridge_node.main(args=[])
        node.destroy_node.assert_called_once_with()
        assert not context.ok()
    finally:
        rclpy.try_shutdown()
