"""前方運動学の単体テスト。ROS の通信は使わない。

手先位置の期待値は、robot_state_publisher（KDL）の tf 出力と照合した値
（2026-11-23、docs/so101/rl_prep.md の D2 作業で確認）。
"""

import numpy as np
import pytest

from so101_rl_env.kinematics import load_chain
from so101_rl_env.urdf import default_urdf_path


@pytest.fixture(scope='module')
def chain():
    return load_chain(default_urdf_path())


def test_chain_joint_order(chain):
    assert chain.joint_names == (
        'shoulder_pan', 'shoulder_lift', 'elbow_flex',
        'wrist_flex', 'wrist_roll')


def test_limits_match_urdf_and_calibration(chain):
    expected = {
        'shoulder_pan': (-1.91986, 1.91986),
        'shoulder_lift': (-1.74533, 1.74533),
        'elbow_flex': (-1.69, 1.69),
        'wrist_flex': (-1.65806, 1.65806),
        'wrist_roll': (-2.74385, 2.84121),
        'gripper': (-0.174533, 1.74533),
    }
    for name, (lower, upper) in expected.items():
        got = chain.limits[name]
        assert got[0] == pytest.approx(lower, abs=1e-9)
        assert got[1] == pytest.approx(upper, abs=1e-9)


def test_fk_zero_pose(chain):
    tcp = chain.tcp_position({})
    assert tcp == pytest.approx(
        [0.391361470, -0.000009212, 0.226469710], abs=1e-6)


def test_fk_posed(chain):
    q = {'shoulder_pan': 0.3, 'shoulder_lift': -0.4, 'elbow_flex': 0.7,
         'wrist_flex': -0.2, 'wrist_roll': 0.5, 'gripper': 0.9}
    assert chain.tcp_position(q) == pytest.approx(
        [0.324781045, -0.092449714, 0.173415135], abs=1e-6)
    q2 = {'shoulder_pan': -1.0, 'shoulder_lift': 0.9, 'elbow_flex': -1.2,
          'wrist_flex': 0.8, 'wrist_roll': -2.0}
    assert chain.tcp_position(q2) == pytest.approx(
        [0.251658751, 0.344297878, 0.136157777], abs=1e-6)


def test_gripper_does_not_move_tcp(chain):
    base = {'shoulder_lift': -0.3, 'elbow_flex': 0.4}
    a = chain.tcp_position({**base, 'gripper': -0.1})
    b = chain.tcp_position({**base, 'gripper': 1.5})
    assert a == pytest.approx(b, abs=1e-12)


def test_pan_rotation_keeps_distance_to_pan_origin(chain):
    q = {'shoulder_lift': -0.5, 'elbow_flex': 0.9, 'wrist_flex': 0.3}
    _, frames0 = chain.fk(q)
    pan_origin = frames0[0][0]
    d0 = np.linalg.norm(chain.tcp_position(q) - pan_origin)
    for angle in (-1.2, 0.7, 1.9):
        moved = chain.tcp_position({**q, 'shoulder_pan': angle})
        assert np.linalg.norm(moved - pan_origin) == pytest.approx(
            d0, abs=1e-9)


def test_jacobian_matches_finite_difference(chain):
    q = {'shoulder_pan': 0.3, 'shoulder_lift': -0.4, 'elbow_flex': 0.7,
         'wrist_flex': -0.2, 'wrist_roll': 0.5}
    jac = chain.jacobian(q)
    eps = 1e-6
    for i, name in enumerate(chain.joint_names):
        plus = dict(q)
        minus = dict(q)
        plus[name] += eps
        minus[name] -= eps
        fd = (chain.tcp_position(plus) - chain.tcp_position(minus)) / (2 * eps)
        assert jac[:, i] == pytest.approx(fd, abs=1e-5)
