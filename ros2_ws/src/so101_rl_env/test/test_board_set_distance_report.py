"""合成値だけで盤面集合の距離集計と入力契約を確認する。"""

from copy import deepcopy
from inspect import Parameter, signature
from math import copysign

import pytest

from so101_rl_env import board_set_distance_report as report

SETTINGS = (
    'allowed_combinations', 'forbidden_combinations',
    'allowed_template_ids', 'forbidden_template_ids',
)


def _board(group_id, color, block_pos, targets):
    """targets は (指示 ID, 置き場色, 中心) の列。"""
    return {
        'board': {'group_id': group_id, 'color': color,
                  'block_pos': block_pos},
        'assignments': [
            {'instruction_id': key, 'zone_color': zone, 'template_id': 'base'}
            for key, zone, _ in targets
        ],
        'zone_centers': {zone: center for _, zone, center in targets},
    }


@pytest.fixture
def inputs():
    """期待順と入力順を意図的にずらし、指示 ID は盤面間で重ねる。"""
    return {
        'board_inputs': [
            _board('second', 'blue', [0, 0, 0], [
                ('a', 'yellow', [0, 2, 0]), ('b', 'green', [3, 4, 0]),
            ]),
            _board('first', 'red', [0, 0, 0], [
                ('b', 'green', [3, 4, 0]), ('a', 'yellow', [2, 0, 0]),
            ]),
        ],
        'expected_group_ids': ['first', 'second'],
        'expected_count': 2,
        'allowed_combinations': [
            ('red', 'yellow'), ('red', 'green'), ('blue', 'yellow'),
            ('blue', 'green'), ('green', 'blue'), ('green', 'yellow'),
        ],
        'forbidden_combinations': [('red', 'blue')],
        'allowed_template_ids': ['base'],
        'forbidden_template_ids': ['eval_e1'],
        'axes': [1, 0],
        'metric': 'euclidean',
    }


def _ids(*pairs):
    return [{'group_id': g, 'instruction_id': i} for g, i in pairs]


def _stats(distances):
    return {
        'instruction_count': len(distances),
        'sorted_distance_m': distances,
        'min_distance_m': distances[0] if distances else None,
        'max_distance_m': distances[-1] if distances else None,
    }


def test_result_shape_and_values(inputs):
    original = deepcopy(inputs)
    result = report.report_board_set_distances(**inputs)
    assert inputs == original
    boards = result.pop('boards')
    assert boards == [
        report.observe_board_initial_zone_distances(
            **item, **{key: inputs[key] for key in (
                'expected_count', 'axes', 'metric', *SETTINGS)})
        for item in reversed(inputs['board_inputs'])
    ]
    # キーの完全一致により、合否や適格性の項目がないことも確かめる。
    assert result == {
        'schema_version': 1,
        'axes': [0, 1],
        'metric': 'euclidean',
        'board_count': 2,
        **_stats([2.0, 2.0, 5.0, 5.0]),
        'min_instructions': _ids(('first', 'a'), ('second', 'a')),
        'max_instructions': _ids(('first', 'b'), ('second', 'b')),
        'zero_distance_instructions': [],
        'colors': [
            {'color': 'red', 'board_count': 1, **_stats([2.0, 5.0])},
            {'color': 'blue', 'board_count': 1, **_stats([2.0, 5.0])},
            {'color': 'green', 'board_count': 0, **_stats([])},
        ],
        'zone_colors': [
            {'zone_color': 'yellow', **_stats([2.0, 2.0]),
             'declared_centers': [
                 {'zone_center': [2.0, 0.0, 0.0], 'group_ids': ['first']},
                 {'zone_center': [0.0, 2.0, 0.0], 'group_ids': ['second']},
             ]},
            {'zone_color': 'green', **_stats([5.0, 5.0]),
             'declared_centers': [
                 {'zone_center': [3.0, 4.0, 0.0],
                  'group_ids': ['first', 'second']},
             ]},
            {'zone_color': 'blue', **_stats([]), 'declared_centers': []},
        ],
        'duplicate_position_groups': [
            {'position_key': [0.0, 0.0, 0.0],
             'group_ids': ['first', 'second']},
        ],
    }


def test_zero_distance_on_selected_axes(inputs):
    for item in inputs['board_inputs']:
        item['zone_centers']['yellow'] = [0, 0, 7]
    result = report.report_board_set_distances(**inputs)
    expected = _ids(('first', 'a'), ('second', 'a'))
    assert result['zero_distance_instructions'] == expected
    assert result['min_instructions'] == expected
    assert result['min_distance_m'] == 0.0


@pytest.mark.parametrize(('position', 'duplicated'), [
    ([-1e-10, 0, 0], True),
    ([1e-8, 0, 0], False),
])
def test_position_groups_use_rounded_key(inputs, position, duplicated):
    inputs['board_inputs'][0]['board']['block_pos'] = position
    result = report.report_board_set_distances(**inputs)
    groups = result['duplicate_position_groups']
    assert [g['group_ids'] for g in groups] == (
        [['first', 'second']] if duplicated else [])
    assert result['boards'][1]['block_pos'] == [float(v) for v in position]


def test_centers_are_compared_without_rounding(inputs):
    inputs['board_inputs'][0]['zone_centers']['green'] = [3 + 1e-12, 4, 0]
    result = report.report_board_set_distances(**inputs)
    green = result['zone_colors'][1]
    assert [c['group_ids'] for c in green['declared_centers']] == [
        ['first'], ['second'],
    ]


def test_iterators_are_reused_across_boards(inputs):
    expected = report.report_board_set_distances(**inputs)
    for key in ('board_inputs', 'expected_group_ids', 'axes', *SETTINGS):
        inputs[key] = (value for value in inputs[key])
    assert report.report_board_set_distances(**inputs) == expected


def test_observes_each_board_once(inputs, monkeypatch):
    observe = report.observe_board_initial_zone_distances
    calls = []

    def counting(board, **kwargs):
        calls.append(board['group_id'])
        return observe(board, **kwargs)

    monkeypatch.setattr(
        report, 'observe_board_initial_zone_distances', counting)
    report.report_board_set_distances(**inputs)
    assert calls == ['second', 'first']


@pytest.mark.parametrize('group_ids', [
    [], 'first', {'first', 'second'}, None, ['first', ''], ['first', '  '],
    ['first', 1], ['first', 'second', 'first'],
    ['first'], ['first', 'second', 'third'], ['first', 'other'],
])
def test_rejects_expected_group_ids(inputs, group_ids):
    inputs['expected_group_ids'] = group_ids
    with pytest.raises(ValueError):
        report.report_board_set_distances(**inputs)


def test_rejects_duplicate_board(inputs):
    inputs['board_inputs'].append(deepcopy(inputs['board_inputs'][0]))
    with pytest.raises(ValueError, match='group_idに重複'):
        report.report_board_set_distances(**inputs)


@pytest.mark.parametrize('mutate', [
    lambda item: item.pop('zone_centers'),
    lambda item: item.update(extra=None),
])
def test_rejects_item_keys(inputs, mutate):
    mutate(inputs['board_inputs'][0])
    with pytest.raises(ValueError, match='キーが一致しません'):
        report.report_board_set_distances(**inputs)


@pytest.mark.parametrize('board_inputs', [None, 'boards', {}, [None], []])
def test_rejects_board_inputs(inputs, board_inputs):
    inputs['board_inputs'] = board_inputs
    with pytest.raises(ValueError):
        report.report_board_set_distances(**inputs)


@pytest.mark.parametrize(('key', 'value'), [
    ('axes', '01'), ('axes', iter('01')), ('axes', b'\x00\x01'),
    ('axes', {0, 1}), ('axes', []), ('axes', iter([])), ('axes', None),
    ('metric', 'manhattan'), ('expected_count', 1),
    ('forbidden_combinations', [('red', 'green')]),
    ('forbidden_template_ids', ['base']),
    ('allowed_template_ids', 'base'),
])
def test_delegated_validation(inputs, key, value):
    inputs[key] = value
    with pytest.raises(ValueError):
        report.report_board_set_distances(**inputs)


def test_has_no_defaults():
    parameters = signature(report.report_board_set_distances).parameters
    assert all(p.default is Parameter.empty for p in parameters.values())


def test_position_key_has_no_negative_zero(inputs):
    for item in inputs['board_inputs']:
        item['board']['block_pos'] = [-1e-10, -0.0, 0]
    result = report.report_board_set_distances(**inputs)
    key = result['duplicate_position_groups'][0]['position_key']
    assert [copysign(1.0, value) for value in key] == [1.0, 1.0, 1.0]
