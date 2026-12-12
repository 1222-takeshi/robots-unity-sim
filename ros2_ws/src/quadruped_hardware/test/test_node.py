"""ノードの起動（rclpy が使えるときだけ）。実機の接続は行わない。"""
import os

import pytest

rclpy = pytest.importorskip('rclpy')

from quadruped_hardware import node as node_mod  # noqa: E402
from helpers import NAMES, TEMPLATE  # noqa: E402


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _build(**params):
    from rclpy.node import Node
    n = node_mod.DriverNode.__new__(node_mod.DriverNode)
    # Node.__init__ にパラメータの上書きを渡して、DriverNode.__init__ と同じ手順を踏む
    orig = Node.__init__

    def init(self, name, **kw):
        orig(self, name,
             parameter_overrides=[
                 rclpy.parameter.Parameter(k, value=v)
                 for k, v in params.items()],
             **kw)
    Node.__init__ = init
    try:
        return node_mod.DriverNode()
    finally:
        Node.__init__ = orig


def test_node_starts_with_mock_and_publishes_joint_states():
    n = _build(transport='mock')
    try:
        got = []
        from sensor_msgs.msg import JointState
        n.create_subscription(JointState, '/joint_states', got.append, 10)
        for _ in range(30):
            rclpy.spin_once(n, timeout_sec=0.05)
        assert got and got[-1].name == NAMES
        assert len(got[-1].position) == 8 and len(got[-1].velocity) == 8
    finally:
        n.shutdown()
        n.destroy_node()


def test_node_accepts_joint_commands_in_the_contract_format():
    import time
    n = _build(transport='mock')
    try:
        from sensor_msgs.msg import JointState
        pub = n.create_publisher(JointState, '/joint_commands', 10)
        got = []
        n.create_subscription(JointState, '/joint_states', got.append, 10)
        cmd = JointState()
        cmd.name = ['fl_hip_pitch']
        cmd.position = [0.3]
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            cmd.header.stamp = n.get_clock().now().to_msg()
            pub.publish(cmd)
            rclpy.spin_once(n, timeout_sec=0.05)
            if n.driver.output_on and got and abs(got[-1].position[0] - 0.3) < 0.05:
                break
        assert n.driver.output_on is True
        assert got and got[-1].position[0] == pytest.approx(0.3, abs=0.05)
    finally:
        n.shutdown()
        n.destroy_node()


def test_node_refuses_real_without_real_enable():
    with pytest.raises(ValueError, match='real_enable'):
        _build(transport='real', max_velocity_rad_s=1.0)


def test_node_refuses_real_with_an_uncalibrated_file():
    with pytest.raises(ValueError, match='calibrated'):
        _build(transport='real', real_enable=True, max_velocity_rad_s=1.0)


def test_node_refuses_real_without_an_explicit_max_velocity(tmp_path):
    cal = tmp_path / 'cal.yaml'
    cal.write_text(open(TEMPLATE).read().replace('calibrated: false',
                                                 'calibrated: true'))
    with pytest.raises(ValueError, match='max_velocity_rad_s'):
        _build(transport='real', real_enable=True,
               calibration_file=str(cal))


def test_node_refuses_the_undefined_real_transport(tmp_path):
    cal = tmp_path / 'cal.yaml'
    cal.write_text(open(TEMPLATE).read().replace('calibrated: false',
                                                 'calibrated: true'))
    with pytest.raises(ValueError, match='not defined yet'):
        _build(transport='real', real_enable=True, max_velocity_rad_s=1.0,
               calibration_file=str(cal))
    assert os.path.isfile(str(cal))
