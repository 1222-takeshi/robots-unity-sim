"""ROS を使わず、合成データで箱コライダー照合の計算を確かめる。"""
import math
from types import SimpleNamespace

import pytest

from verify_scenario_colliders import (
    collider_metrics, compare_expected, environment_scale, grid_origin, meta_key_presence,
    odom_path, scan_metrics, segment_rectangle_distance,
)


ALIGN = {'range_u': [0, 10], 'range_v': [0, 4]}


def test_grid_origin():
    assert grid_origin(ALIGN) == (5, 2)


def test_environment_scale():
    environment = {'scale_factor': 0.5, 'ground_extent_m_param': 2}
    assert environment_scale(environment, ALIGN) == (0.5, 'environment.scale_factor')
    scale, source = environment_scale({'ground_extent_m_param': 2}, ALIGN)
    assert scale == 0.2
    assert 'environment.ground_extent_m_param' in source


def test_odom_path():
    samples = [(0, 0, 0), (2, 0, 0), (2, 0.5, 0)]
    assert odom_path(samples, ALIGN, 0.5) == [(5, 2), (9, 2), (9, 1)]


def test_odom_path_with_initial_yaw():
    samples = [(3, 4, math.pi / 2), (3, 6, 0), (2.5, 6, 0)]
    assert odom_path(samples, ALIGN, 0.5)[1] == pytest.approx((9, 2))
    assert odom_path(samples, ALIGN, 0.5)[2] == pytest.approx((9, 1))


@pytest.mark.parametrize(('start', 'end', 'expected'), [
    ((-1, 3), (3, 3), 1),
    ((-2, 1), (1, 4), math.sqrt(0.5)),
    ((3, 3), (3, 3), math.sqrt(2)),
    ((-1, 2), (0, 2), 0),
    ((-1, 1), (3, 1), 0),
])
def test_segment_rectangle_distance(start, end, expected):
    assert segment_rectangle_distance(start, end, ((0, 2), (0, 2))) == pytest.approx(expected)


def test_boxes_at_laser_height():
    boxes = [
        {'center': [2, 0.25, 3], 'size': [1, 0.5, 2]},
        {'center': [2, 1.25, 0], 'size': [1, 0.5, 1]},
        {'center': [2, 0.75, 1], 'size': [1, 0.5, 1]},
    ]
    result = collider_metrics([(0, 0), (4, 0)], boxes, 0.5, 0.25, 0.12, 0.12)
    assert result['boxes_at_laser_height'] == 2
    assert result['geometric_min_distance_m'] == 0.25
    assert result['nearest_box_index'] == 2


def test_laser_forward_offset_changes_geometric_distance():
    samples = [(3, 4, math.pi / 2), (3, 4, math.pi)]
    boxes = [{'center': [5, 0.25, 1.5], 'size': [1, 0.5, 0.6]}]
    scale = 0.5
    path = odom_path(samples, ALIGN, scale)
    laser_path = odom_path(samples, ALIGN, scale, laser_forward_m=0.05)
    baseline = collider_metrics(path, boxes, scale, 0.25, 0.12, 0.12)
    shifted = collider_metrics(path, boxes, scale, 0.25, 0.12, 0.12,
                               laser_path=laser_path)

    assert baseline['geometric_min_distance_m'] == pytest.approx(0.10)
    assert shifted['geometric_min_distance_m'] == pytest.approx(0.05)
    assert shifted['nearest_box_index'] == 0
    assert shifted['contact_box_count'] == 0
    assert shifted['contact_box_indices'] == []


def test_finite_beams():
    scans = [
        SimpleNamespace(range_min=0.25, range_max=2,
                        ranges=[0, 0.25, 1, 2, 3, math.inf, math.nan]),
        SimpleNamespace(range_min=0.5, range_max=3, ranges=[0.25, 3]),
    ]
    assert scan_metrics(scans) == {
        'scan_count': 2, 'beam_count': 9, 'finite_beam_count': 4,
        'finite_ratio': 4 / 9, 'min_finite_range_m': 0.25,
    }


def test_contact_after_expansion():
    near = {'center': [2, 0.125, 0.75], 'size': [1, 0.25, 1]}
    high = {'center': [2, 1, 0], 'size': [1, 0.25, 1]}
    far = {'center': [2, 0.125, 1], 'size': [1, 0.25, 1]}
    boxes = [high, far] + [near] * 21
    path = [(0, 0), (4, 0)]
    assert collider_metrics(path, boxes, 0.5, 0.25, 0, 0.125)['contact_box_count'] == 0
    result = collider_metrics(path, boxes, 0.5, 0.25, 0.25, 0.125)
    assert result['contact_box_count'] == 21
    assert result['contact_box_indices'] == list(range(2, 22))


def test_required_meta_keys():
    assert meta_key_presence({'robot': 'diffdrive', 'seed': None, 'qos_override': None}) == {
        'robot': True, 'run_id': False, 'mode': False, 'started_at': False,
        'git': False, 'seed': True, 'clock_source': False, 'hashes': False,
        'profile': False, 'bag': False, 'qos_override': True,
    }


def test_expected_values():
    expected = {'scan_count': 2, 'path_start_u': 5.00001, 'min_finite_range_m': None}
    computed = {'scan_count': 3, 'path_start_u': 5.00002, 'min_finite_range_m': None}
    assert compare_expected(expected, computed) == {
        'scan_count': {'expected': 2, 'computed': 3, 'match': False},
        'path_start_u': {'expected': 5.00001, 'computed': 5.00002, 'match': True},
        'min_finite_range_m': {'expected': None, 'computed': None, 'match': True},
    }
