"""擬似 Unity の CDR 符号化が ROS 2 の実装と一致する（R-21 の CI 側の前提）。"""
import importlib.util
import os

import pytest

pytest.importorskip('rclpy')

from rclpy.serialization import deserialize_message, serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

_p = os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'tools', 'sim2real', 'fake_unity_so101.py')
_spec = importlib.util.spec_from_file_location('fake_unity_so101', os.path.abspath(_p))
fake = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(fake)


def test_joint_state_encode_matches_rclpy_and_decode_roundtrips():
    names = list(fake.JOINTS)
    pos = [0.1 * i for i in range(6)]
    vel = [-0.01 * i for i in range(6)]
    raw = fake.encode_joint_state(12, 345, names, pos, vel)
    msg = deserialize_message(raw, JointState)
    assert list(msg.name) == names and list(msg.position) == pytest.approx(pos)
    assert list(msg.velocity) == pytest.approx(vel) and msg.header.stamp.sec == 12 and msg.header.stamp.nanosec == 345
    out = JointState()
    out.name = ['gripper', 'elbow_flex']
    out.position = [0.5, -0.5]
    assert fake.decode_joint_state(serialize_message(out)) == (['gripper', 'elbow_flex'], [0.5, -0.5])


def test_clock_encode_matches_rclpy():
    msg = deserialize_message(fake.encode_clock(7, 250000000), Clock)
    assert msg.clock.sec == 7 and msg.clock.nanosec == 250000000
