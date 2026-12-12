"""合成盤面でテンプレート割当の集計と入力契約を確認する。"""

from copy import deepcopy

import pytest

from so101_rl_env import board_template_assignment_report as report


@pytest.fixture
def inputs():
    """申告順と盤面入力順を意図的にずらす。"""
    def board(group_id, color, assignments):
        return {
            'board': {
                'group_id': group_id, 'color': color, 'block_pos': [1, 2, 3],
            },
            'assignments': [
                {'instruction_id': key, 'zone_color': zone,
                 'template_id': template}
                for key, zone, template in assignments
            ],
        }

    return {
        'board_inputs': [
            board('different', 'blue', [
                ('shared_a', 'green', 'base'),
                ('shared_z', 'yellow', 'train_p2'),
            ]),
            board('same', 'red', [
                ('shared_z', 'green', 'train_p2'),
                ('shared_a', 'yellow', 'train_p2'),
            ]),
        ],
        'expected_group_ids': ['same', 'different'],
        'expected_count': 2,
        'allowed_combinations': [
            ('red', 'yellow'), ('blue', 'green'), ('red', 'green'),
            ('green', 'yellow'), ('blue', 'yellow'), ('green', 'blue'),
        ],
        'forbidden_combinations': [('red', 'blue')],
        'allowed_template_ids': ['train_p2', 'train_p1', 'base'],
        'forbidden_template_ids': ['eval_e2'],
    }


def test_observations(inputs):
    original = deepcopy(inputs)
    result = report.report_board_template_assignments(**inputs)
    assert inputs == original
    assert (result['schema_version'], result['board_count'],
            result['instruction_count']) == (1, 2, 4)
    same, different = result['boards']
    assert [same['group_id'], different['group_id']] == ['same', 'different']
    assert same['color'] == 'red'
    assert same['instructions'] == [
        dict(row, group_id='same', color='red', block_pos=[1, 2, 3])
        for row in inputs['board_inputs'][1]['assignments']
    ]
    assert same['template_ids'] == ['train_p2', 'train_p2']
    assert different['template_ids'] == ['base', 'train_p2']
    assert (same['distinct_template_count'],
            same['max_template_instruction_count']) == (1, 2)
    assert (different['distinct_template_count'],
            different['max_template_instruction_count']) == (2, 1)
    assert same['template_instruction_counts'] == [
        {'template_id': 'train_p2', 'instruction_count': 2},
    ]
    assert different['template_instruction_counts'] == [
        {'template_id': 'base', 'instruction_count': 1},
        {'template_id': 'train_p2', 'instruction_count': 1},
    ]
    assert result['distinct_template_count_distribution'] == [
        {'value': 1, 'count': 1, 'group_ids': ['same']},
        {'value': 2, 'count': 1, 'group_ids': ['different']},
    ]
    assert result['colors'] == [
        {'color': 'red', 'board_count': 1, 'instruction_count': 2},
        {'color': 'blue', 'board_count': 1, 'instruction_count': 2},
        {'color': 'green', 'board_count': 0, 'instruction_count': 0},
    ]
    assert result['reused_instruction_ids'] == [
        {'instruction_id': key, 'group_ids': ['same', 'different']}
        for key in ('shared_z', 'shared_a')
    ]


def test_distinct_template_count_distribution_order(inputs):
    another = deepcopy(inputs['board_inputs'][1])
    another['board']['group_id'] = 'another'
    inputs['board_inputs'].append(another)
    inputs['expected_group_ids'] = ['different', 'another', 'same']
    result = report.report_board_template_assignments(**inputs)
    assert result['distinct_template_count_distribution'] == [
        {'value': 1, 'count': 2, 'group_ids': ['another', 'same']},
        {'value': 2, 'count': 1, 'group_ids': ['different']},
    ]


def test_template_cells_and_declaration_order(inputs):
    for key in inputs.keys() - {'expected_count'}:
        inputs[key] = iter(inputs[key])
    result = report.report_board_template_assignments(**inputs)
    used, unused, base = result['templates']
    assert [row['template_id'] for row in result['templates']] == [
        'train_p2', 'train_p1', 'base',
    ]
    assert (used['instruction_count'], used['board_count'],
            used['group_ids']) == (3, 2, ['same', 'different'])
    assert (base['instruction_count'], base['board_count'],
            base['group_ids']) == (1, 1, ['different'])
    assert (unused['instruction_count'], unused['board_count'],
            unused['group_ids']) == (0, 0, [])
    assert used['by_color'] == [
        {'color': color, 'instruction_count': count}
        for color, count in [('red', 2), ('blue', 1), ('green', 0)]
    ]
    assert used['by_zone_color'] == [
        {'zone_color': zone, 'instruction_count': count}
        for zone, count in [('yellow', 2), ('green', 1), ('blue', 0)]
    ]
    assert used['by_combination'] == [
        {'color': color, 'zone_color': zone, 'instruction_count': count}
        for color, zone, count in [
            ('red', 'yellow', 1), ('blue', 'green', 0), ('red', 'green', 1),
            ('green', 'yellow', 0), ('blue', 'yellow', 1),
            ('green', 'blue', 0),
        ]
    ]
    for field in ('by_color', 'by_zone_color', 'by_combination'):
        assert unused[field] == [
            dict(row, instruction_count=0) for row in used[field]
        ]


class UnhashableStr(str):
    __hash__ = None


@pytest.mark.parametrize('group_ids', [
    [], ['same', 'same'], ['same', ' '], ['same', 1],
    ['same'], ['same', 'different', 'missing'],
    ['same', UnhashableStr('different')],
])
def test_invalid_expected_group_ids(inputs, group_ids):
    inputs['expected_group_ids'] = group_ids
    with pytest.raises(ValueError):
        report.report_board_template_assignments(**inputs)


def test_empty_board_inputs(inputs):
    inputs['board_inputs'] = []
    with pytest.raises(ValueError, match='一致しません'):
        report.report_board_template_assignments(**inputs)


def test_duplicate_board_group_id(inputs):
    boards = inputs['board_inputs']
    boards[0]['board']['group_id'] = boards[1]['board']['group_id']
    with pytest.raises(ValueError, match='重複'):
        report.report_board_template_assignments(**inputs)


def test_propagates_expansion_error(inputs):
    inputs['board_inputs'][0]['assignments'][0]['template_id'] = 'eval_e2'
    with pytest.raises(ValueError, match='禁止されたテンプレート'):
        report.report_board_template_assignments(**inputs)


def test_board_input_keys_must_match(inputs):
    inputs['board_inputs'][0]['extra'] = None
    with pytest.raises(ValueError, match='キー'):
        report.report_board_template_assignments(**inputs)


def test_all_arguments_required(inputs):
    for key in inputs:
        kwargs = {name: value for name, value in inputs.items() if name != key}
        with pytest.raises(TypeError, match=key):
            report.report_board_template_assignments(**kwargs)
