"""姿勢推定ノードの起動と /imu -> /posture の対応づけ
（rclpy が使えるときだけ）。"""
import math
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from quadruped_gait import posture_node as node_mod  # noqa: E402

G = 9.80665
DEG_TO_RAD = math.pi / 180.0


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _build(**params):
    from rclpy.node import Node
    n = node_mod.PostureNode.__new__(node_mod.PostureNode)
    orig = Node.__init__

    def init(self, name, **kw):
        orig(self, name,
             parameter_overrides=[
                 rclpy.parameter.Parameter(k, value=v)
                 for k, v in params.items()],
             **kw)
    Node.__init__ = init
    try:
        return node_mod.PostureNode()
    finally:
        Node.__init__ = orig


def _imu_msg(t_s, accel, gyro=(0.0, 0.0, 0.0)):
    from sensor_msgs.msg import Imu
    msg = Imu()
    msg.header.stamp.sec = int(t_s)
    msg.header.stamp.nanosec = int(round((t_s - int(t_s)) * 1e9))
    msg.header.frame_id = 'imu_link'
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
    return msg


def _drive(node, accel, gyro=(0.0, 0.0, 0.0), outputs=260):
    """同じ姿勢の /imu を 50 Hz 間隔で流し、/posture の最後の値を返す。

    相補フィルタ（alpha = 0.98）の収束には 200 回以上の更新が要るため、
    送信回数ではなく受信した /posture の件数で更新回数を数える
    （発見前に送った /imu は届かないため）。
    """
    from geometry_msgs.msg import Vector3Stamped
    from sensor_msgs.msg import Imu
    got = []
    node.create_subscription(Vector3Stamped, '/posture', got.append, 10)
    pub = node.create_publisher(Imu, '/imu', 10)
    i = 0
    deadline = time.monotonic() + 30.0
    while len(got) < outputs and time.monotonic() < deadline:
        pub.publish(_imu_msg(1000.0 + i * 0.02, accel, gyro))
        i += 1
        rclpy.spin_once(node, timeout_sec=0.02)
    assert got, 'no /posture published'
    return got[-1]


def test_level_stays_zero():
    n = _build()
    try:
        out = _drive(n, (0.0, 0.0, G))
        assert abs(out.vector.x) < 1e-6
        assert abs(out.vector.y) < 1e-6
        assert out.header.frame_id == 'imu_link'
    finally:
        n.destroy_node()


def test_static_pitch_and_roll_converge():
    n = _build()
    try:
        # 機首下げ 30 deg: 上向きベクトルは胴体座標で -x 成分を持つ。
        a = 30.0 * DEG_TO_RAD
        out = _drive(n, (-math.sin(a) * G, 0.0, math.cos(a) * G))
        assert abs(out.vector.y - a) < 0.5 * DEG_TO_RAD
        assert abs(out.vector.x) < 0.5 * DEG_TO_RAD
        # 左側が上 20 deg: 上向きベクトルは +y 成分を持つ。
        b = 20.0 * DEG_TO_RAD
        out = _drive(n, (0.0, math.sin(b) * G, math.cos(b) * G))
        assert abs(out.vector.x - b) < 0.5 * DEG_TO_RAD
        assert abs(out.vector.y) < 0.5 * DEG_TO_RAD
    finally:
        n.destroy_node()
