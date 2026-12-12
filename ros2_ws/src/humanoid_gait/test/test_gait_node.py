"""歩容ノードの起動と /cmd_vel -> /joint_commands の形式確認
（rclpy が使えるときだけ）。

見るのは関節契約の形式（関節名・単位 [rad]・周期）と、移動指令で位相が
進み、指令なしでは安全状態（差し替え点、骨格では中立姿勢）になること。
歩行の成立は確認に含めない（確認方法どおり）。
"""
import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from humanoid_gait import gait_node as node_mod  # noqa: E402
from humanoid_gait.gait import JOINT_NAMES, safe_state_positions  # noqa: E402
from humanoid_gait.gait import GaitConfig  # noqa: E402

CONFIG_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                           'config', 'gait_params.yaml')


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _build(**params):
    from rclpy.node import Node
    n = node_mod.GaitNode.__new__(node_mod.GaitNode)
    orig = Node.__init__

    def init(self, name, **kw):
        orig(self, name,
             parameter_overrides=[
                 rclpy.parameter.Parameter(k, value=v)
                 for k, v in params.items()],
             **kw)
    Node.__init__ = init
    try:
        return node_mod.GaitNode()
    finally:
        Node.__init__ = orig


def _collect(node, seconds, cmd=None):
    """node 自身に付けた pub/sub で /joint_commands を集める。

    最初のメッセージが届くまで（発見待ち）最大 5 秒待ち、その後 seconds 秒
    集める。
    """
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import JointState
    got = []
    node.create_subscription(JointState, '/joint_commands', got.append, 10)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)

    def spin_for(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if cmd is not None:
                pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)

    deadline = time.monotonic() + 5.0
    while not got and time.monotonic() < deadline:
        if cmd is not None:
            pub.publish(cmd)
        rclpy.spin_once(node, timeout_sec=0.02)
    spin_for(seconds)
    return got


def test_publishes_safe_state_without_command():
    n = _build()
    try:
        got = _collect(n, 0.4)
        assert len(got) >= 10, 'period is not the contract rate (50 Hz)'
        safe = tuple(safe_state_positions(GaitConfig()))
        for msg in got:
            assert msg.name == JOINT_NAMES
            assert tuple(msg.position) == safe
            assert msg.header.stamp.sec > 0 or msg.header.stamp.nanosec > 0
        assert n._step == 0, 'phase must not advance without a command'
    finally:
        n.destroy_node()


def test_phase_advances_with_command():
    from geometry_msgs.msg import Twist
    n = _build()
    try:
        cmd = Twist()
        cmd.linear.x = 0.2
        got = _collect(n, 0.6, cmd=cmd)
        assert len(got) >= 10
        for msg in got:
            assert msg.name == JOINT_NAMES
            assert len(msg.position) == len(JOINT_NAMES)
        assert n._step > 0, 'phase is not advancing under a move command'
    finally:
        n.destroy_node()


def test_turn_only_command_also_counts_as_moving():
    from geometry_msgs.msg import Twist
    n = _build()
    try:
        cmd = Twist()
        cmd.angular.z = 0.5
        _collect(n, 0.6, cmd=cmd)
        assert n._step > 0
    finally:
        n.destroy_node()


def test_parameter_overrides_and_params_file():
    n = _build(steps_per_cycle=80)
    try:
        assert n.config.steps_per_cycle == 80
        assert n.config.phase_offset == [0.0, 0.5]
    finally:
        n.destroy_node()
    n = _build(params_file=CONFIG_YAML)
    try:
        assert n.config.steps_per_cycle == 100
    finally:
        n.destroy_node()
