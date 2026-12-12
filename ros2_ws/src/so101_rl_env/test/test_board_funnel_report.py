"""board_funnel_report の合成テスト (名称と数値はすべて架空)."""

from copy import deepcopy
import inspect

import pytest

from so101_rl_env.board_funnel_report import board_funnel_report

STAGES = ['s_in', 's_begin', 's_done', 's_keep']
_OK, _NG, _SKIP, _UNSEEN = (
    'successful', 'unsuccessful', 'not_attempted', 'unobserved')


class _Text(str):
    pass


class _Dict(dict):
    pass


class _Int(int):
    pass


def _config(**overrides):
    config = {
        'axes': [{'axis': 'shape', 'values': ['cube', 'ball']}],
        'strata': [{'values': {'shape': 'cube'}, 'target': 3},
                   {'values': {'shape': 'ball'}, 'target': 1}],
        'stages': list(STAGES),
        'reason_codes': ['r_a', 'r_b'],
        'metric_names': ['m_one'],
        'teacher_started_stage': 's_begin',
        'teacher_succeeded_stage': 's_done',
        'instructions_per_board': 2,
        'not_attempted_reason_codes': ['n_a', 'n_b'],
    }
    return {**config, **overrides}


def _instruction(instruction_id, status, code='n_a'):
    return {'instruction_id': instruction_id, 'status': status,
            'not_attempted_reason_code': code if status == _SKIP else None}


def _board(board_id, disposition, statuses, stage=None, *, shape='cube',
           reserve=False, metric=None):
    """stage は pending なら到達段階、rejected なら棄却段階."""
    reached = {'pending': stage, 'adopted': STAGES[-1]}.get(disposition)
    rejection = code = None
    if disposition == 'rejected':
        rejection, code = stage, 'r_a'
        reached = dict(zip(STAGES[1:], STAGES)).get(stage)
    return {
        'board_id': board_id, 'values': {'shape': shape},
        'is_reserve': reserve, 'disposition': disposition,
        'reached_stage': reached, 'rejection_stage': rejection,
        'reason_code': code, 'metrics': {'m_one': metric},
        'instructions': [
            _instruction(f'i{n}', status)
            for n, status in enumerate(statuses)]}


def _records():
    return [
        _board('b1', 'adopted', [_OK, _OK], metric=5),
        _board('b2', 'rejected', [_OK, _NG], 's_done', metric=2),
        _board('b3', 'rejected', [_OK, _OK], 's_keep'),
        _board('b4', 'rejected', [_SKIP, _SKIP], 's_in', reserve=True),
        _board('b5', 'pending', [_NG, _SKIP], 's_begin'),
        _board('b6', 'not_started', [_SKIP, _SKIP], reserve=True),
        _board('b7', 'unobserved', [_UNSEEN, _UNSEEN], reserve=True),
        _board('c1', 'adopted', [_OK, _OK], shape='ball'),
        _board('c2', 'adopted', [_OK, _OK], shape='ball', reserve=True),
    ]


def _report(records, **overrides):
    return board_funnel_report(records, **_config(**overrides))


def _counts(total, successful, unsuccessful, skipped, unobserved, rate,
            by_code):
    return {
        'total': total, 'started': successful + unsuccessful,
        'successful': successful, 'unsuccessful': unsuccessful,
        'not_attempted': skipped, 'unobserved': unobserved,
        'success_rate': rate,
        'not_attempted_by_reason': dict(zip(['n_a', 'n_b'], by_code))}


def test_stage_funnel_counts_boards():
    report = _report(_records())
    cube, ball = report['strata']
    assert report['schema_version'] == 1
    assert report['stages'] == STAGES
    assert (cube['boards'], ball['boards']) == (7, 2)
    assert 'candidates' not in cube
    assert [s['denominator'] for s in cube['stages']] == [7, 4, 4, 2]
    assert [s['reached'] for s in cube['stages']] == [4, 4, 2, 1]
    assert [s['rejected'] for s in cube['stages']] == [1, 0, 1, 1]
    assert [s['not_attempted'] for s in cube['stages']] == [2, 0, 1, 0]
    assert [s['reached_rate'] for s in cube['stages']] == [
        4 / 7, 1.0, 0.5, 0.5]
    assert [s['rejection_rate'] for s in cube['stages']] == [
        1 / 7, 0.0, 0.25, 0.5]
    assert cube['teacher'] == {
        'eligible': 4, 'started': 4, 'succeeded': 2, 'success_rate': 0.5,
        'not_started': 0, 'rejected_at_start': 0, 'pending_before_start': 0}
    assert cube['stages'][0]['rejected_by_reason'] == {'r_a': 1, 'r_b': 0}
    assert cube['dispositions'] == {
        'unobserved': 1, 'not_started': 1, 'pending': 1,
        'rejected': 3, 'adopted': 1}


def test_decided_rate_excludes_undecided_boards():
    cube, ball = _report(_records())['strata']
    assert cube['decided'] == {
        'boards': 4, 'adopted': 1, 'rejected': 3,
        'adoption_rate': 0.25, 'rejection_rate': 0.75}
    assert ball['decided']['rejection_rate'] == 0.0


def test_instruction_success_rate_uses_started():
    cube = _report(_records())['strata'][0]
    counts = dict(cube['instructions'])
    by_disposition = counts.pop('by_disposition')
    assert counts == _counts(14, 5, 2, 5, 2, 5 / 7, [5, 0])
    assert by_disposition == {
        'unobserved': _counts(2, 0, 0, 0, 2, None, [0, 0]),
        'not_started': _counts(2, 0, 0, 2, 0, None, [2, 0]),
        'pending': _counts(2, 0, 1, 1, 0, 0.0, [1, 0]),
        'rejected': _counts(6, 3, 1, 2, 0, 0.75, [2, 0]),
        'adopted': _counts(2, 2, 0, 0, 0, 1.0, [0, 0])}


def test_not_attempted_reasons_are_split_in_configured_order():
    board = _board('b1', 'not_started', [_SKIP, _SKIP])
    board['instructions'][1]['not_attempted_reason_code'] = 'n_b'
    cube = _report(
        [board], not_attempted_reason_codes=['n_c', 'n_b', 'n_a'])['strata'][0]
    by_reason = cube['instructions']['not_attempted_by_reason']
    assert list(by_reason.items()) == [('n_c', 0), ('n_b', 1), ('n_a', 1)]


def test_rejection_reasons_are_in_configured_order():
    cube = _report(
        _records(), reason_codes=['r_c', 'r_b', 'r_a'])['strata'][0]
    assert [list(s['rejected_by_reason'].items()) for s in cube['stages']] == [
        [('r_c', 0), ('r_b', 0), ('r_a', count)] for count in [1, 0, 1, 1]]


def test_empty_strata_have_none_rates():
    for stratum in _report([])['strata']:
        assert stratum['boards'] == 0
        assert stratum['decided']['adoption_rate'] is None
        assert stratum['decided']['rejection_rate'] is None
        assert len(stratum['stages']) == len(STAGES)
        for stage in stratum['stages']:
            assert stage['denominator'] == 0
            assert stage['reached_rate'] is None
            assert stage['rejection_rate'] is None
        assert stratum['teacher']['success_rate'] is None
        instructions = stratum['instructions']
        assert instructions['total'] == 0
        assert instructions['success_rate'] is None
        assert instructions['not_attempted_by_reason'] == {'n_a': 0, 'n_b': 0}
        assert len(instructions['by_disposition']) == 5
        for counts in instructions['by_disposition'].values():
            assert counts == _counts(0, 0, 0, 0, 0, None, [0, 0])


def test_shortage_is_not_filled_from_other_strata():
    cube, ball = _report(_records())['strata']
    assert (cube['adopted'], cube['shortage'], cube['surplus']) == (1, 2, 0)
    assert (ball['adopted'], ball['shortage'], ball['surplus']) == (2, 0, 1)
    assert cube['reserves']['reserve_total'] == 3
    assert cube['reserves']['reserve_consumed'] == 1
    assert ball['reserves']['reserve_consumed'] == 1


def test_metrics_use_board_id():
    metric = _report(_records())['strata'][0]['metrics']['m_one']
    assert metric['adopted'] == {
        'total': 1, 'missing': 0,
        'values': [{'board_id': 'b1', 'value': 5}]}
    assert metric['rejected'] == {
        'total': 3, 'missing': 2,
        'values': [{'board_id': 'b2', 'value': 2}]}


def test_report_has_exact_schema_keys():
    report = _report(_records())
    assert set(report) == {'schema_version', 'stages', 'strata'}
    counts = {
        'total', 'started', 'successful', 'unsuccessful', 'not_attempted',
        'unobserved', 'success_rate', 'not_attempted_by_reason'}
    dispositions = {
        'unobserved', 'not_started', 'pending', 'rejected', 'adopted'}
    for stratum in report['strata']:
        assert set(stratum) == {
            'values', 'target', 'boards', 'dispositions', 'stages',
            'teacher', 'reserves', 'adopted', 'shortage', 'surplus',
            'metrics', 'decided', 'instructions'}
        assert set(stratum['values']) == {'shape'}
        assert set(stratum['dispositions']) == dispositions
        for stage in stratum['stages']:
            assert set(stage) == {
                'stage', 'denominator', 'reached', 'rejected',
                'not_attempted', 'rejection_rate', 'reached_rate',
                'rejected_by_reason'}
        assert set(stratum['teacher']) == {
            'eligible', 'started', 'succeeded', 'success_rate',
            'not_started', 'rejected_at_start', 'pending_before_start'}
        assert set(stratum['reserves']) == {
            'primary_total', 'reserve_total', 'reserve_consumed',
            'reserve_not_started', 'reserve_unobserved'}
        assert set(stratum['metrics']) == {'m_one'}
        groups = stratum['metrics']['m_one']
        assert set(groups) == {'adopted', 'rejected'}
        for group in groups.values():
            assert set(group) == {'total', 'missing', 'values'}
            for item in group['values']:
                assert set(item) == {'board_id', 'value'}
        assert set(stratum['decided']) == {
            'boards', 'adopted', 'rejected', 'adoption_rate',
            'rejection_rate'}
        instructions = stratum['instructions']
        assert set(instructions) == counts | {'by_disposition'}
        assert set(instructions['by_disposition']) == dispositions
        for item in instructions['by_disposition'].values():
            assert set(item) == counts


def test_no_defaults():
    parameters = inspect.signature(board_funnel_report).parameters
    assert len(parameters) == 10
    for parameter in parameters.values():
        assert parameter.default is inspect.Parameter.empty


def test_input_is_not_mutated_or_shared():
    records, config = _records(), _config()
    before = deepcopy((records, config))
    report = board_funnel_report(records, **config)
    assert (records, config) == before
    report['stages'].clear()
    cube = report['strata'][0]
    cube['values']['shape'] = 'changed'
    cube['metrics']['m_one']['adopted']['values'][0].clear()
    cube['instructions']['not_attempted_by_reason'].clear()
    assert (records, config) == before


def test_generators_are_consumed_once():
    config = _config()
    for key in ('axes', 'strata', 'stages', 'reason_codes', 'metric_names',
                'not_attempted_reason_codes'):
        config[key] = iter(config[key])
    records = _records()
    for record in records:
        record['instructions'] = iter(record['instructions'])
    assert board_funnel_report(iter(records), **config) == _report(_records())


def test_key_order_does_not_matter():
    axes = [{'axis': 'shape', 'values': ['cube']},
            {'axis': 'tone', 'values': ['dim']}]
    strata = [{'values': {'shape': 'cube', 'tone': 'dim'}, 'target': 1}]
    board = _board('b1', 'adopted', [_OK, _OK])
    board['values'] = {'tone': 'dim', 'shape': 'cube'}
    board = dict(reversed(list(board.items())))
    stratum = _report([board], axes=axes, strata=strata)['strata'][0]
    assert stratum['boards'] == 1
    assert stratum['instructions']['successful'] == 2


def test_empty_not_attempted_codes_without_not_attempted():
    cube = _report([_board('b1', 'adopted', [_OK, _OK])],
                   not_attempted_reason_codes=[])['strata'][0]
    assert cube['instructions']['not_attempted_by_reason'] == {}


def test_rejects_not_attempted_with_empty_codes():
    with pytest.raises(ValueError):
        _report([_board('b1', 'not_started', [_SKIP, _SKIP])],
                not_attempted_reason_codes=[])


@pytest.mark.parametrize('disposition, stage, statuses', [
    ('adopted', None, [_OK, _NG]),
    ('adopted', None, [_OK, _SKIP]),
    ('adopted', None, [_OK, _UNSEEN]),
    ('unobserved', None, [_UNSEEN, _OK]),
    ('unobserved', None, [_UNSEEN, _NG]),
    ('unobserved', None, [_UNSEEN, _SKIP]),
    ('not_started', None, [_SKIP, _OK]),
    ('not_started', None, [_SKIP, _NG]),
    ('not_started', None, [_SKIP, _UNSEEN]),
    ('pending', 's_in', [_OK, _UNSEEN]),
    ('rejected', 's_done', [_NG, _UNSEEN]),
])
def test_rejects_inconsistent_statuses(disposition, stage, statuses):
    with pytest.raises(ValueError):
        _report([_board('b1', disposition, statuses, stage)])


@pytest.mark.parametrize('changes', [
    {'extra': 1}, {'board_id': ''}, {'board_id': _Text('b1')},
    {'board_id': None}, {'disposition': 'dropped'},
    {'disposition': ['adopted']}, {'values': {'shape': 'cone'}},
    {'values': _Dict(shape='cube')}, {'metrics': {}},
    {'reached_stage': 's_in'}, {'instructions': None},
    {'instructions': []},
    {'instructions': [_instruction('i0', _OK)]},
    {'instructions': [_instruction(f'i{n}', _OK) for n in range(3)]},
    {'instructions': [_instruction('i0', _OK), _instruction('i0', _OK)]},
])
def test_rejects_bad_record(changes):
    with pytest.raises(ValueError):
        _report([{**_board('b1', 'adopted', [_OK, _OK]), **changes}])


_VALID = _instruction('i1', _SKIP)


def _subclass_key(mapping, name):
    """name のキーだけを str サブクラスに置き換える."""
    return {_Text(key) if key == name else key: value
            for key, value in mapping.items()}


@pytest.mark.parametrize('instruction', [
    None, _Dict(_VALID), {**_VALID, 'extra': 1},
    {'instruction_id': 'i1', 'status': _OK},
    {**_VALID, 'instruction_id': ' '},
    {**_VALID, 'instruction_id': _Text('i1')},
    {**_VALID, 'status': 'done'}, {**_VALID, 'status': _Text(_SKIP)},
    {**_VALID, 'not_attempted_reason_code': None},
    {**_VALID, 'not_attempted_reason_code': 'n_none'},
    {**_VALID, 'not_attempted_reason_code': _Text('n_a')},
    {**_VALID, 'status': _OK}, {**_VALID, 'status': _NG},
    {**_VALID, 'status': _UNSEEN},
    _subclass_key(_VALID, 'status'),
])
def test_rejects_bad_instruction(instruction):
    board = _board('b1', 'pending', [_OK, _OK], 's_in')
    board['instructions'][1] = instruction
    with pytest.raises(ValueError):
        _report([board])


@pytest.mark.parametrize('record', [
    None, _Dict(_board('b1', 'adopted', [_OK, _OK])),
    {key: value
     for key, value in _board('b1', 'adopted', [_OK, _OK]).items()
     if key != 'instructions'},
    _subclass_key(_board('b1', 'adopted', [_OK, _OK]), 'board_id'),
])
def test_rejects_bad_record_shape(record):
    with pytest.raises(ValueError):
        _report([record])


def test_rejects_duplicate_board_id_across_strata():
    with pytest.raises(ValueError):
        _report([_board('b1', 'adopted', [_OK, _OK]),
                 _board('b1', 'adopted', [_OK, _OK], shape='ball')])


@pytest.mark.parametrize('overrides', [
    {'instructions_per_board': 0}, {'instructions_per_board': -1},
    {'instructions_per_board': True}, {'instructions_per_board': 2.0},
    {'instructions_per_board': None},
    {'instructions_per_board': _Int(2)},
    {'not_attempted_reason_codes': None},
    {'not_attempted_reason_codes': 'n_a'},
    {'not_attempted_reason_codes': {'n_a'}},
    {'not_attempted_reason_codes': ['n_a', 'n_a']},
    {'not_attempted_reason_codes': [' ']},
    {'not_attempted_reason_codes': [_Text('n_a')]},
    {'stages': ['s_in']},
])
def test_rejects_bad_config(overrides):
    with pytest.raises(ValueError):
        _report([], **overrides)
