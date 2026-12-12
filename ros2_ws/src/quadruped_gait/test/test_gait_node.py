"""歩容ノードの起動と /cmd_vel -> /joint_commands の対応づけ
（rclpy が使えるときだけ）。"""
import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from quadruped_gait import gait_node as node_mod  # noqa: E402
from quadruped_gait.gait import GaitConfig  # noqa: E402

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


def _cycle_rows(**cfg_overrides):
    cfg = GaitConfig()
    for k, v in cfg_overrides.items():
        setattr(cfg, k, v)
    return {tuple(node_mod.joint_positions_for_phase(cfg, i / cfg.steps_per_cycle))
            for i in range(cfg.steps_per_cycle)}


def test_stands_neutral_without_command():
    n = _build()
    try:
        got = _collect(n, 0.4)
        assert got, 'no /joint_commands published'
        neutral = tuple(node_mod.neutral_positions(GaitConfig()))
        for msg in got:
            assert msg.name == node_mod.JOINT_NAMES
            assert tuple(msg.position) == neutral
    finally:
        n.destroy_node()


def test_forward_command_walks_the_reference_cycle():
    from geometry_msgs.msg import Twist
    n = _build()
    try:
        cmd = Twist()
        cmd.linear.x = 0.2
        got = _collect(n, 1.2, cmd=cmd)
        assert len(got) >= 10
        rows = _cycle_rows()
        moving = [m for m in got if tuple(m.position) in rows]
        assert len(moving) >= 5, 'published positions are not on the reference cycle'
        distinct = {tuple(m.position) for m in moving}
        assert len(distinct) >= 3, 'phase is not advancing'
    finally:
        n.destroy_node()


def test_backward_and_turn_mappings():
    from geometry_msgs.msg import Twist
    n = _build()
    try:
        back = Twist()
        back.linear.x = -0.2
        got = _collect(n, 0.8, cmd=back)
        rows_back = _cycle_rows(direction=-1.0)
        assert any(tuple(m.position) in rows_back for m in got)

        turn = Twist()
        turn.angular.z = 0.5
        got = _collect(n, 0.8, cmd=turn)
        rows_turn = _cycle_rows(turn=0.5)
        assert any(tuple(m.position) in rows_turn for m in got)
    finally:
        n.destroy_node()


def test_parameter_overrides_and_params_file():
    n = _build(stride_mm=20.0)
    try:
        assert n.config.stride == 20.0
        assert n.config.hip_height == 95.0
    finally:
        n.destroy_node()
    n = _build(params_file=CONFIG_YAML)
    try:
        assert n.config.stride == 36.0
    finally:
        n.destroy_node()


def test_unreachable_parameters_do_not_publish():
    # 股高が脚の最大リーチ（110 mm）を超えると足先目標が到達不能になる。
    # ノードは落ちず、指令を出さない（発見後の tick を含むよう長めに回す）。
    import time as _time
    n = _build(hip_height_mm=200.0)
    try:
        from sensor_msgs.msg import JointState
        got = []
        n.create_subscription(JointState, '/joint_commands', got.append, 10)
        deadline = _time.monotonic() + 1.5
        while _time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=0.02)
        assert got == []
    finally:
        n.destroy_node()
