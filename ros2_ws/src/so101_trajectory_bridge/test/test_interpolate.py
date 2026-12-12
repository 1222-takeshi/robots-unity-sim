"""受け口の補間（interpolate）の単体テスト。ROS の通信は使わない。"""
from so101_trajectory_bridge.interpolate import interpolate

NAMES = ['a', 'b']
POINTS = [(0.0, {'a': 0.0, 'b': 1.0}),
          (1.0, {'a': 1.0, 'b': 1.0}),
          (3.0, {'a': 2.0, 'b': -1.0})]


def test_before_first_and_after_last():
    assert interpolate(POINTS, NAMES, -1.0) == {'a': 0.0, 'b': 1.0}
    assert interpolate(POINTS, NAMES, 99.0) == {'a': 2.0, 'b': -1.0}


def test_linear_between_points():
    mid = interpolate(POINTS, NAMES, 0.5)
    assert abs(mid['a'] - 0.5) < 1e-9
    assert abs(mid['b'] - 1.0) < 1e-9
    mid = interpolate(POINTS, NAMES, 2.0)
    assert abs(mid['a'] - 1.5) < 1e-9
    assert abs(mid['b'] - 0.0) < 1e-9


def test_exact_point():
    assert interpolate(POINTS, NAMES, 1.0) == {'a': 1.0, 'b': 1.0}
