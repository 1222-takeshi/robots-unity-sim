"""合成設定で盤面への指示展開の検証条件を確かめる。"""

from copy import deepcopy

import pytest

from so101_rl_env import board_instructions as bi


_DEFAULT = object()


def _board():
    return {'group_id': 'g', 'color': 'red', 'block_pos': [0.1, 0.2, 0.02]}


def _config():
    return {
        'expected_count': 2,
        'allowed_combinations': [
            ('red', 'red'), ['red', 'blue'], ('blue', 'blue')],
        'forbidden_combinations': [('red', 'green')],
        'allowed_template_ids': ['base', 'train_p1'],
        'forbidden_template_ids': ['eval_e1'],
        'assignments': [
            {'instruction_id': 'to-blue', 'zone_color': 'blue',
             'template_id': 'train_p1'},
            {'instruction_id': 'to-red', 'zone_color': 'red',
             'template_id': 'train_p1'},
        ],
    }


def _call(board=_DEFAULT, **overrides):
    return bi.expand_board_instructions(
        _board() if board is _DEFAULT else board,
        **{**_config(), **overrides})


def test_expansion_preserves_assignment_order_and_copies_position():
    board, config = _board(), _config()
    before = deepcopy((board, config))
    result = bi.expand_board_instructions(
        board, **{**config, 'assignments': iter(config['assignments'])})
    assert result == [
        {'group_id': 'g', 'instruction_id': 'to-blue',
         'block_pos': [0.1, 0.2, 0.02], 'color': 'red',
         'zone_color': 'blue', 'template_id': 'train_p1'},
        {'group_id': 'g', 'instruction_id': 'to-red',
         'block_pos': [0.1, 0.2, 0.02], 'color': 'red',
         'zone_color': 'red', 'template_id': 'train_p1'},
    ]
    result[0]['block_pos'][0] = 9
    assert result[1]['block_pos'][0] == 0.1
    assert (board, config) == before


def test_count_comes_from_configuration():
    result = _call(
        expected_count=1, allowed_combinations=[('red', 'yellow')],
        forbidden_combinations=[], forbidden_template_ids=[],
        assignments=[{'instruction_id': 'only', 'zone_color': 'yellow',
                      'template_id': 'base'}])
    assert [row['instruction_id'] for row in result] == ['only']


@pytest.mark.parametrize('patch', [
    {'zone_color': 'green'},       # 禁止された組み合わせ
    {'zone_color': 'yellow'},      # 許可にも禁止にもない組み合わせ
    {'zone_color': 'purple'},      # 未知の色
    {'zone_color': ['red']},
    {'template_id': 'eval_e1'},    # 禁止されたテンプレート
    {'template_id': 'train_p2'},   # 許可にも禁止にもないテンプレート
    {'template_id': 'unknown'},
    {'template_id': ['base']},
    {'instruction_id': 'to-blue'},  # 指示 ID の重複
    {'zone_color': 'blue'},         # 置き場の重複
    {'instruction_id': ' '},
    {'instruction_id': 1},
    {'extra': None},
])
def test_invalid_assignment(patch):
    assignments = _config()['assignments']
    assignments[1].update(patch)
    before = deepcopy(assignments)
    with pytest.raises(ValueError):
        _call(assignments=assignments)
    assert assignments == before


@pytest.mark.parametrize('assignments', [
    _config()['assignments'][:1],
    _config()['assignments'] + [
        {'instruction_id': 'more', 'zone_color': 'red',
         'template_id': 'base'}],
    [_config()['assignments'][0],
     {k: v for k, v in _config()['assignments'][1].items()
      if k != 'template_id'}],
    [_config()['assignments'][0], None],
    'ab', None, {'a': 1}, set(),
])
def test_invalid_assignments(assignments):
    with pytest.raises(ValueError):
        _call(assignments=assignments)


@pytest.mark.parametrize('overrides', [
    {'expected_count': True}, {'expected_count': 0},
    {'expected_count': -1}, {'allowed_template_ids': []},
    {'expected_count': 2.0}, {'expected_count': 1},
    {'expected_count': 3},
    {'allowed_combinations': [('red', 'red'), ['red', 'red']]},
    {'forbidden_combinations': [('red', 'green'), ('red', 'green')]},
    {'forbidden_combinations': [('red', 'blue')]},
    {'allowed_combinations': [('red', 'purple'), ('red', 'blue')]},
    {'allowed_combinations': ['rb', ('red', 'blue')]},
    {'allowed_combinations': [(['red'], 'red'), ('red', 'blue')]},
    {'forbidden_combinations': [('red', 'purple')]},
    {'forbidden_combinations': {('red', 'green')}},
    {'forbidden_combinations': [('blue', 'blue')]},
    {'allowed_combinations': [('red',), ('red', 'blue')]},
    {'allowed_combinations': [('red', 'red', 'blue'), ('red', 'blue')]},
    {'allowed_combinations': {('red', 'red'), ('red', 'blue')}},
    {'allowed_combinations': None},
    {'allowed_template_ids': ['base', 'base']},
    {'forbidden_template_ids': ['eval_e1', 'eval_e1']},
    {'forbidden_template_ids': ['base']},
    {'allowed_template_ids': ['base', 'unknown']},
    {'allowed_template_ids': [['base']]},
    {'forbidden_template_ids': ['unknown']},
    {'forbidden_template_ids': {'eval_e1'}},
    {'allowed_template_ids': {'base', 'train_p1'}},
    {'allowed_template_ids': 'base'},
    {'forbidden_template_ids': None},
])
def test_invalid_configuration(overrides):
    def unread():
        pytest.fail('設定の検証前に割当が読み込まれました')
        yield

    with pytest.raises(ValueError):
        _call(assignments=unread(), **overrides)


@pytest.mark.parametrize('board', [
    {**_board(), 'color': 'purple'},
    {**_board(), 'color': ['red']},
    {**_board(), 'color': 'green'},   # 許可された組み合わせが無い
    {**_board(), 'group_id': ' '},
    {**_board(), 'block_pos': [float('nan'), 0, 0]},
    {**_board(), 'block_pos': (0, 0, 0)},
    {**_board(), 'extra': None},
    {k: v for k, v in _board().items() if k != 'color'},
    None,
])
def test_invalid_board(board):
    with pytest.raises(ValueError):
        _call(board=board)


@pytest.mark.parametrize('missing', list(_config()))
def test_every_setting_is_required(missing):
    config = _config()
    del config[missing]
    with pytest.raises(TypeError):
        bi.expand_board_instructions(_board(), **config)


@pytest.mark.parametrize('patch,match', [
    ({'zone_color': 'green'}, '禁止された組み合わせ'),
    ({'zone_color': 'yellow'}, '許可されていない組み合わせ'),
    ({'zone_color': 'purple'}, '置き場色が未知'),
    ({'template_id': 'eval_e1'}, '禁止されたテンプレート'),
    ({'template_id': 'train_p2'}, '許可されていないテンプレート'),
    ({'template_id': 'unknown'}, 'テンプレートが未知'),
])
def test_rejection_reasons_are_distinct(patch, match):
    assignments = _config()['assignments']
    assignments[1].update(patch)
    with pytest.raises(ValueError, match=match):
        _call(assignments=assignments)


def test_templates_may_differ_within_a_board():
    assignments = _config()['assignments']
    assignments[1]['template_id'] = 'base'
    result = _call(
        assignments=assignments,
        allowed_combinations=iter(_config()['allowed_combinations']))
    assert [r['template_id'] for r in result] == ['train_p1', 'base']
