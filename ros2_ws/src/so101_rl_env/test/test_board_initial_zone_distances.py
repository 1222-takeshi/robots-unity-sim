"""合成値だけで距離観測を確認し、正式な条件は一切固定しない。"""

from copy import deepcopy
from math import copysign

import pytest

from so101_rl_env import board_initial_zone_distances as distances


@pytest.fixture
def config():
    return {
        'board': {'group_id': 'board-1', 'color': 'red',
                  'block_pos': [1, 2, 3]},
        'expected_count': 2,
        'allowed_combinations': [
            ('red', 'blue'), ['red', 'yellow'], ('blue', 'blue'),
        ],
        'forbidden_combinations': [('red', 'green')],
        'allowed_template_ids': ['base', 'train_p1', 'train_p3'],
        'forbidden_template_ids': ['eval_e1'],
        'assignments': [
            {'instruction_id': 'to-blue', 'zone_color': 'blue',
             'template_id': 'train_p1'},
            {'instruction_id': 'to-yellow', 'zone_color': 'yellow',
             'template_id': 'train_p1'},
        ],
        'zone_centers': {'yellow': [1, 0, 3], 'blue': [4, -2, 15]},
        'axes': (1, 0),
        'metric': 'euclidean',
    }


def test_result_shape_and_values(config):
    assert distances.observe_board_initial_zone_distances(**config) == {
        'schema_version': 1,
        'group_id': 'board-1',
        'color': 'red',
        'block_pos': [1.0, 2.0, 3.0],
        'axes': [0, 1],
        'metric': 'euclidean',
        'rows': [
            {'instruction_id': 'to-blue', 'zone_color': 'blue',
             'template_id': 'train_p1', 'zone_center': [4.0, -2.0, 15.0],
             'delta_m': [3.0, -4.0, 12.0], 'distance_m': 5.0},
            {'instruction_id': 'to-yellow', 'zone_color': 'yellow',
             'template_id': 'train_p1', 'zone_center': [1.0, 0.0, 3.0],
             'delta_m': [0.0, -2.0, 0.0], 'distance_m': 2.0},
        ],
        'min_distance_m': 2.0,
        'max_distance_m': 5.0,
        'min_instruction_ids': ['to-yellow'],
        'max_instruction_ids': ['to-blue'],
        'zero_distance_instruction_ids': [],
    }


@pytest.mark.parametrize(('axes', 'expected'), [
    ((0, 1), [5.0, 2.0]),
    ((0, 1, 2), [13.0, 2.0]),
    ((0,), [3.0, 0.0]),
])
def test_selected_axes(config, axes, expected):
    config['axes'] = axes
    result = distances.observe_board_initial_zone_distances(**config)
    assert [row['distance_m'] for row in result['rows']] == expected
    assert [row['delta_m'] for row in result['rows']] == [
        [3.0, -4.0, 12.0], [0.0, -2.0, 0.0],
    ]


def test_ties_follow_assignment_order(config):
    config['assignments'].reverse()
    config['zone_centers']['yellow'] = [-2, 6, 3]
    result = distances.observe_board_initial_zone_distances(**config)
    assert result['min_distance_m'] == result['max_distance_m'] == 5.0
    assert result['min_instruction_ids'] == ['to-yellow', 'to-blue']
    assert result['max_instruction_ids'] == ['to-yellow', 'to-blue']


def test_zero_on_selected_axes(config):
    config['zone_centers']['blue'] = [1, 2, 15]
    result = distances.observe_board_initial_zone_distances(**config)
    assert result['rows'][0]['delta_m'] == [0.0, 0.0, 12.0]
    assert result['rows'][0]['distance_m'] == 0.0
    assert result['zero_distance_instruction_ids'] == ['to-blue']


def test_coordinates_keep_raw_precision(config):
    start, center = 0.0000000001, 0.0000000004
    config['board']['block_pos'][0] = start
    config['zone_centers']['blue'][0] = center
    config['axes'] = [0]
    result = distances.observe_board_initial_zone_distances(**config)
    row = result['rows'][0]
    assert result['block_pos'][0] == start
    assert row['zone_center'][0] == center
    assert row['delta_m'][0] == center - start
    assert row['distance_m'] == center - start


def test_signed_zero_and_integer_coordinates(config):
    config['board']['block_pos'] = [-0.0, 2, 3]
    config['zone_centers']['blue'] = [-0.0, 2, 3]
    result = distances.observe_board_initial_zone_distances(**config)
    row = result['rows'][0]
    for values in (result['block_pos'], row['zone_center'], row['delta_m']):
        assert all(type(value) is float for value in values)
        assert all(copysign(1.0, value) == 1.0 for value in values)


def test_mutation_isolation(config):
    shared_center = config['zone_centers']['blue']
    config['zone_centers']['yellow'] = shared_center
    config['axes'] = [0, 1]
    before = deepcopy(config)
    result = distances.observe_board_initial_zone_distances(**config)
    assert config == before

    blue, yellow = result['rows']
    result['block_pos'][0] = 99
    result['axes'].append(2)
    blue['zone_center'][0] = 99
    blue['delta_m'][0] = 99
    result['min_instruction_ids'].clear()
    assert yellow['zone_center'] == [4.0, -2.0, 15.0]
    assert yellow['delta_m'] == [3.0, -4.0, 12.0]
    assert result['max_instruction_ids'] == ['to-blue', 'to-yellow']
    assert config == before


@pytest.mark.parametrize('centers', [
    {'blue': [4, -2, 15]},
    {'blue': [4, -2, 15], 'yellow': [1, 0, 3], 'green': [0, 0, 0]},
    [('blue', [4, -2, 15]), ('yellow', [1, 0, 3])],
])
def test_invalid_center_mapping(config, centers):
    config['zone_centers'] = centers
    with pytest.raises(ValueError):
        distances.observe_board_initial_zone_distances(**config)


@pytest.mark.parametrize('center', [
    [float('nan'), 0, 0], [float('inf'), 0, 0], [True, 0, 0],
    (0, 0, 0), [0, 0], ['0', 0, 0], '000',
])
def test_invalid_center_coordinate(config, center):
    config['zone_centers']['blue'] = center
    with pytest.raises(ValueError):
        distances.observe_board_initial_zone_distances(**config)


@pytest.mark.parametrize('axes', [[], [0, 0], [3], [True], '01'])
def test_invalid_axes(config, axes):
    config['axes'] = axes
    with pytest.raises(ValueError):
        distances.observe_board_initial_zone_distances(**config)


@pytest.mark.parametrize('metric', ['manhattan', None, ['euclidean']])
def test_invalid_metric(config, metric):
    config['metric'] = metric
    with pytest.raises(ValueError):
        distances.observe_board_initial_zone_distances(**config)


def test_forbidden_assignment(config):
    config['assignments'][0]['zone_color'] = 'green'
    config['zone_centers']['green'] = config['zone_centers'].pop('blue')
    with pytest.raises(ValueError):
        distances.observe_board_initial_zone_distances(**config)


@pytest.mark.parametrize(('start', 'center', 'message'), [
    ([-1e308, 0, 0], [1e308, 0, 0], '位置が有限ではありません'),
    ([0, 0, -1e308], [0, 0, 1e308], '位置が有限ではありません'),
    ([0, 0, 0], [1.3e308, 1.3e308, 0], '位置が有限ではありません'),
])
# 既存の座標検証が丸めで溢れる大きさを先に拒否するため、
# 有限でない座標差や距離はここへ届かない。
def test_huge_coordinates_are_rejected(config, start, center, message):
    config['board']['block_pos'] = start
    config['zone_centers']['blue'] = center
    with pytest.raises(ValueError, match=message):
        distances.observe_board_initial_zone_distances(**config)


def test_single_instruction(config):
    config['expected_count'] = 1
    config['allowed_combinations'].remove(['red', 'yellow'])
    config['assignments'].pop()
    del config['zone_centers']['yellow']
    result = distances.observe_board_initial_zone_distances(**config)
    assert len(result['rows']) == 1
    assert result['min_distance_m'] == result['max_distance_m'] == 5.0
    assert result['min_instruction_ids'] == ['to-blue']
    assert result['max_instruction_ids'] == ['to-blue']
