"""合成データで盤面単位の採用条件を検証する。"""

from copy import deepcopy

import pytest

from so101_rl_env import board_adoption as ba


def _rows(*instructions):
    return [
        dict(episode_id=f'e{i}', group_id='g', instruction_id=instruction,
             block_pos=[0, 0, 0], success=True)
        for i, instruction in enumerate(instructions)
    ]


@pytest.mark.parametrize('instructions', [('b', 'c', 'a'), ('a', 'b'), ('a',)])
def test_adoption(instructions):
    rows = _rows(*(instructions[1:] + instructions[:1]))
    rows[0]['block_pos'][0] = 1e-12
    before = deepcopy(rows)
    result = ba.adopt_board(
        iter(rows), expected_count=len(instructions),
        expected_instructions=iter(instructions),
    )
    originals = {r['instruction_id']: r for r in rows}
    assert result == [{r['instruction_id']: r for r in before}[i]
                      for i in instructions]
    for adopted in result:
        original = originals[adopted['instruction_id']]
        assert adopted is not original
        assert adopted['block_pos'] is not original['block_pos']
    result[0]['block_pos'][0] = 1
    result[0]['success'] = False
    assert rows == before


@pytest.mark.parametrize('patch', [
    {'block_pos': [1e-9, 0, 0]},
    {'block_pos': [True, 0, 0]},
    {'success': False},
    {'success': 1},
    {'instruction_id': 'a'},
    {'instruction_id': 'c'},
    {'episode_id': 'e0'},
    {'group_id': 'other'},
    {'episode_id': ''},
    {'group_id': ' '},
    {'instruction_id': '\t'},
    {'extra': None}, {'episode_id': 1},
    {'block_pos': [float('nan'), 0, 0]}, {'block_pos': (0, 0, 0)},
    {'block_pos': [0, 0]},
])
def test_invalid_row(patch):
    rows = _rows('a', 'b')
    rows[1].update(patch)
    before = deepcopy(rows)
    with pytest.raises(ValueError):
        ba.adopt_board(
            rows, expected_count=2, expected_instructions=['a', 'b'],
        )
    assert rows == before


@pytest.mark.parametrize('attempts', [
    _rows('a'),
    _rows('a', 'b', 'c'),
    [_rows('a')[0], {k: v for k, v in _rows('b')[0].items()
                     if k != 'success'}],
    [_rows('a')[0], None],
    'ab',
    b'ab',
    {'a': 1, 'b': 2},
    None,
])
def test_invalid_attempts(attempts):
    with pytest.raises(ValueError):
        ba.adopt_board(
            attempts, expected_count=2, expected_instructions=['a', 'b'],
        )


@pytest.mark.parametrize('count,instructions', [
    (True, ['a']),
    (0, []),
    (1.0, ['a']),
    (2, ['a']),
    (2, ['a', 'a']),
    (1, [' ']),
    (1, [1]),
    (2, 'ab'),
    (2, b'ab'),
    (2, {'a': 1, 'b': 2}),
    (1, None), (2, {'a', 'b'}), (-1, []), (1, ['a', 'b']),
])
def test_invalid_config(count, instructions):
    def unread_rows():
        pytest.fail('設定の検証前に試行が読み込まれました')
        yield

    with pytest.raises(ValueError):
        ba.adopt_board(
            unread_rows(), expected_count=count,
            expected_instructions=instructions,
        )


@pytest.mark.parametrize('kwargs', [
    {},
    {'expected_count': 1},
    {'expected_instructions': ['a']},
])
def test_required_keywords(kwargs):
    with pytest.raises(TypeError):
        ba.adopt_board(_rows('a'), **kwargs)
