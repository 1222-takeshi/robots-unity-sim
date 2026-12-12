"""教師完遂の観測集計を、正式集合・登録値を含まない合成記録で検証する。"""

import inspect

import pytest

from so101_rl_env.teacher_completion_report import (
    teacher_completion_report)


def _observation(**overrides):
    row = {'first_action': [0.1, -0.2], 'attached': True,
           'gripper': 0.5, 'grasp_offset': 0.01, 'lift': 0.03,
           'placement_distance': 0.02, 'released': True, 'duration': 4.0}
    row.update(overrides)
    return row


def _attempt(attempt_id='a', segment='s1', placement='near',
             completed=True, reason=None, **observation):
    return {'attempt_id': attempt_id, 'segment': segment,
            'placement': placement, 'completed': completed,
            'drop_reason_code': reason, **_observation(**observation)}


def _instruction(instruction_id, completed=True, reason=None,
                 **observation):
    return {'instruction_id': instruction_id, 'completed': completed,
            'drop_reason_code': reason, **_observation(**observation)}


def _board(board_id='b1', color='red', placement='near',
           instructions=None):
    return {'board_id': board_id, 'target_color': color,
            'placement': placement,
            'instructions': instructions if instructions is not None
            else [_instruction('i1'), _instruction('i2')]}


def _report(attempts=(), boards=(), **overrides):
    settings = {'segments': ['s1', 's2'],
                'placements': ['near', 'far'],
                'target_colors': ['red', 'blue'],
                'drop_reason_codes': ['miss', 'timeout'],
                'instructions_per_board': 2}
    settings.update(overrides)
    return teacher_completion_report(attempts, boards, **settings)


def _cell(rows, **keys):
    return next(row for row in rows
                if all(row[key] == value for key, value in keys.items()))


def test_rates_reasons_zero_cells_and_raw_observations():
    attempts = [
        _attempt(),
        _attempt('b', completed=False, reason='miss', attached=False,
                 grasp_offset=None, lift=None, placement_distance=None,
                 released=False),
        _attempt('c', segment='s2', placement='far', completed=False,
                 reason='timeout'),
    ]
    boards = [
        _board(),
        _board('b2', instructions=[
            _instruction('i1', completed=False, reason='miss'),
            _instruction('i2', completed=False, reason='miss')]),
        _board('b2b', instructions=[
            _instruction('i1'),
            _instruction('i2', completed=False, reason='timeout')]),
        _board('b3', color='blue', placement='far'),
    ]
    report = _report(attempts, boards)
    assert report['schema_version'] == 1
    assert len(report['segment_placement']) == 4
    assert len(report['board_color_placement']) == 4
    cell = _cell(report['segment_placement'], segment='s1',
                 placement='near')
    assert (cell['attempted'], cell['completed'], cell['dropped']) \
        == (2, 1, 1)
    assert cell['completion_rate'] == 0.5
    assert cell['dropped_by_reason'] == {'miss': 1, 'timeout': 0}
    empty = _cell(report['segment_placement'], segment='s1',
                  placement='far')
    assert empty['attempted'] == 0 and empty['completion_rate'] is None
    board = _cell(report['board_color_placement'], target_color='red',
                  placement='near')
    # 盤面率は盤面単位、脱落内訳は指示単位で混ぜない。
    # 全成功1・一部成功1・全脱落1で、盤面率1/3と指示完遂率3/6を分ける。
    assert (board['boards'], board['all_completed'],
            board['not_all_completed']) == (3, 1, 2)
    assert board['all_completed_rate'] == 1 / 3
    assert board['dropped_instructions_by_reason'] == {
        'miss': 2, 'timeout': 1}
    assert _cell(report['board_color_placement'], target_color='blue',
                 placement='near')['all_completed_rate'] is None
    kept = report['observations']['segment_attempts'][1]
    assert kept['first_action'] == [0.1, -0.2]
    assert kept['lift'] is None and kept['duration'] == 4.0
    assert report['observations']['boards'][0]['board_id'] == 'b1'


def test_empty_inputs_and_explicit_instruction_count():
    report = _report(instructions_per_board=5, drop_reason_codes=[])
    assert all(cell['completion_rate'] is None
               for cell in report['segment_placement'])
    board = _board(instructions=[_instruction(str(n)) for n in range(5)])
    report = _report(boards=[board], instructions_per_board=5,
                     drop_reason_codes=[])
    assert report['board_color_placement'][0]['all_completed_rate'] == 1.0


def test_no_defaults_for_undecided_settings():
    parameters = inspect.signature(teacher_completion_report).parameters
    assert all(p.default is inspect.Parameter.empty
               for p in parameters.values())


@pytest.mark.parametrize('attempts,boards,overrides', [
    ([_attempt(), _attempt()], [], {}),
    ([_attempt(segment='other')], [], {}),
    ([_attempt(placement='other')], [], {}),
    ([_attempt(completed=False)], [], {}),
    ([_attempt(completed=False, reason='other')], [], {}),
    ([_attempt(reason='miss')], [], {}),
    ([_attempt(completed=1)], [], {}),
    ([_attempt(first_action=[])], [], {}),
    ([_attempt(first_action=[float('nan')])], [], {}),
    ([_attempt(gripper=True)], [], {}),
    ([_attempt(grasp_offset=-0.1)], [], {}),
    ([_attempt(duration=float('inf'))], [], {}),
    ([_attempt(first_action=bytearray(b'abc'))], [], {}),
    ([_attempt(first_action='abc')], [], {}),
    ([_attempt(attached=1)], [], {}),
    ([dict(_attempt(), extra=1)], [], {}),
    ([], [_board(), _board()], {}),
    ([], [_board(color='other')], {}),
    ([], [_board(instructions=[_instruction('i1')])], {}),
    ([], [_board(instructions=[_instruction('i1'),
                               _instruction('i1')])], {}),
    ([], [], {'segments': []}),
    ([], [], {'segments': ['s1', 's1']}),
    ([], [], {'drop_reason_codes': ['miss', 'miss']}),
    ([], [], {'instructions_per_board': 0}),
    ([], [], {'instructions_per_board': True}),
])
def test_structural_errors_are_rejected(attempts, boards, overrides):
    with pytest.raises(ValueError):
        _report(attempts, boards, **overrides)


def test_observation_copy_does_not_alias_first_action():
    attempt = _attempt()
    report = _report([attempt])
    attempt['first_action'].append(9.0)
    assert report['observations']['segment_attempts'][0][
        'first_action'] == [0.1, -0.2]


class _Unhashable(str):
    __hash__ = None


def test_huge_int_and_unhashable_text():
    report = _report([_attempt(duration=10 ** 400)])
    assert report['observations']['segment_attempts'][0][
        'duration'] == 10 ** 400
    for attempts, overrides in (
            ([_attempt(attempt_id=_Unhashable('a'))], {}),
            ([], {'segments': [_Unhashable('s1')]})):
        with pytest.raises(ValueError):
            _report(attempts, **overrides)
