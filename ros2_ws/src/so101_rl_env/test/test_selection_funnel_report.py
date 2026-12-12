"""selection_funnel_report の合成テスト (名称と数値はすべて架空)."""

from copy import deepcopy
import inspect

import pytest

from so101_rl_env.selection_funnel_report import selection_funnel_report

STAGES = ['s_in', 's_ready', 's_begin', 's_done', 's_keep']
_AXIS = {'axis': 'shape', 'values': ['cube', 'ball']}
_STRATUM = {'values': {'shape': 'cube'}, 'target': 1}


class _Text(str):
    pass


class _BadEqText(str):
    __hash__ = str.__hash__

    def __eq__(self, other):
        raise RuntimeError('比較不可')


class _BadIterDict(dict):
    def __iter__(self):
        return iter([[]])


def _config(**overrides):
    config = {
        'axes': [deepcopy(_AXIS)],
        'strata': [{'values': {'shape': 'cube'}, 'target': 3},
                   {'values': {'shape': 'ball'}, 'target': 1}],
        'stages': list(STAGES),
        'reason_codes': ['r_a', 'r_b'],
        'metric_names': ['m_one', 'm_two'],
        'teacher_started_stage': 's_begin',
        'teacher_succeeded_stage': 's_done',
    }
    return {**config, **overrides}


def _record(candidate_id, disposition, stage=None, *, shape='cube',
            reserve=False, reason='r_a', metrics=(None, None)):
    """stage は pending なら到達段階、rejected なら棄却段階."""
    reached = {'pending': stage, 'adopted': STAGES[-1]}.get(disposition)
    rejection = code = None
    if disposition == 'rejected':
        rejection, code = stage, reason
        reached = dict(zip(STAGES[1:], STAGES)).get(stage)
    return {
        'candidate_id': candidate_id, 'values': {'shape': shape},
        'is_reserve': reserve, 'disposition': disposition,
        'reached_stage': reached, 'rejection_stage': rejection,
        'reason_code': code,
        'metrics': dict(zip(['m_one', 'm_two'], metrics))}


def _mixed_records():
    return [
        _record('c1', 'adopted', metrics=(5, None)),
        _record('c2', 'rejected', 's_in', metrics=(-2.5, 7)),
        _record('c3', 'rejected', 's_begin', reason='r_b', reserve=True),
        _record('c4', 'rejected', 's_done', metrics=(0, 1)),
        _record('c5', 'pending', 's_ready', metrics=(99, 99)),
        _record('c6', 'pending', 's_begin', reserve=True),
        _record('c7', 'not_started', reserve=True, metrics=(88, 88)),
        _record('c8', 'unobserved', reserve=True),
        _record('c9', 'adopted', metrics=(3, 4)),
        _record('b1', 'adopted', shape='ball'),
        _record('b2', 'adopted', shape='ball', reserve=True),
        _record('b3', 'rejected', 's_ready', shape='ball'),
    ]


def _report(records, **overrides):
    return selection_funnel_report(records, **_config(**overrides))


def _column(stratum, key):
    return [stage[key] for stage in stratum['stages']]


def test_stage_counts_and_identity():
    report = _report(_mixed_records())
    cube, ball = report['strata']
    assert report['schema_version'] == 1
    assert _column(cube, 'denominator') == [9, 6, 6, 4, 2]
    assert _column(cube, 'reached') == [6, 6, 4, 2, 2]
    assert _column(cube, 'rejected') == [1, 0, 1, 1, 0]
    assert _column(cube, 'not_attempted') == [2, 0, 1, 1, 0]
    assert _column(ball, 'denominator') == [3, 3, 2, 2, 2]
    for stratum in report['strata']:
        for stage in stratum['stages']:
            assert stage['denominator'] == (
                stage['reached'] + stage['rejected'] + stage['not_attempted'])
    assert cube['stages'][0]['rejection_rate'] == pytest.approx(1 / 9)
    assert cube['stages'][0]['reached_rate'] == pytest.approx(6 / 9)
    assert ball['stages'][0]['rejection_rate'] == 0.0
    assert ball['stages'][1]['rejection_rate'] == pytest.approx(1 / 3)
    assert cube['stages'][2]['rejected_by_reason'] == {'r_a': 0, 'r_b': 1}
    assert cube['stages'][1]['rejected_by_reason'] == {'r_a': 0, 'r_b': 0}


def test_dispositions_are_kept_apart():
    cube, ball = _report(_mixed_records())['strata']
    assert cube['candidates'] == 9
    assert cube['dispositions'] == {
        'unobserved': 1, 'not_started': 1, 'pending': 2,
        'rejected': 3, 'adopted': 2}
    assert ball['dispositions'] == {
        'unobserved': 0, 'not_started': 0, 'pending': 0,
        'rejected': 1, 'adopted': 2}


def test_empty_stratum_has_none_rates():
    report = _report([])
    assert len(report['strata']) == 2
    for stratum in report['strata']:
        assert stratum['candidates'] == 0
        assert set(stratum['dispositions'].values()) == {0}
        assert _column(stratum, 'denominator') == [0] * 5
        assert _column(stratum, 'rejection_rate') == [None] * 5
        assert _column(stratum, 'reached_rate') == [None] * 5
        assert stratum['teacher']['success_rate'] is None


def test_first_stage_rejection_leaves_later_rates_none():
    cube = _report([_record('c1', 'rejected', 's_in')])['strata'][0]
    assert _column(cube, 'rejected') == [1, 0, 0, 0, 0]
    assert _column(cube, 'rejection_rate') == [1.0, None, None, None, None]
    assert _column(cube, 'reached_rate') == [0.0, None, None, None, None]


def test_teacher_counts():
    cube = _report(_mixed_records())['strata'][0]
    # c4 は開始後の失敗、c6 は開始後に進行中。どちらも未開始ではない。
    assert cube['teacher'] == {
        'eligible': 6, 'started': 4, 'succeeded': 2, 'success_rate': 0.5,
        'not_started': 2, 'rejected_at_start': 1, 'pending_before_start': 1}


def test_teacher_start_at_first_of_two_stages():
    records = [
        _record('c1', 'unobserved'),
        _record('c2', 'not_started'),
        {**_record('c3', 'rejected', 's_in'), 'rejection_stage': 's_a'},
        _record('c4', 'pending', 's_a'),
        {**_record('c5', 'adopted'), 'reached_stage': 's_b'},
    ]
    cube = _report(
        records, stages=['s_a', 's_b'], teacher_started_stage='s_a',
        teacher_succeeded_stage='s_b')['strata'][0]
    # 開始段が先頭段なので、pending_before_start は未観測 + 未着手の2件。
    assert cube['teacher'] == {
        'eligible': 5, 'started': 2, 'succeeded': 1, 'success_rate': 0.5,
        'not_started': 3, 'rejected_at_start': 1, 'pending_before_start': 2}


@pytest.mark.parametrize('records, rate', [
    ([_record('c1', 'rejected', 's_begin')], None),
    ([_record('c1', 'pending', 's_ready')], None),
    ([_record('c1', 'rejected', 's_done')], 0.0),
])
def test_teacher_rate_without_success(records, rate):
    assert _report(records)['strata'][0]['teacher']['success_rate'] == rate


def test_reserves_and_shortage_are_per_stratum():
    cube, ball = _report(_mixed_records())['strata']
    assert cube['reserves'] == {
        'primary_total': 5, 'reserve_total': 4, 'reserve_consumed': 2,
        'reserve_not_started': 1, 'reserve_unobserved': 1}
    assert (cube['adopted'], cube['shortage'], cube['surplus']) == (2, 1, 0)
    assert (ball['adopted'], ball['shortage'], ball['surplus']) == (2, 0, 1)


def test_zero_target():
    strata = [{**_STRATUM, 'target': 0}]
    for records, surplus in ([], 0), ([_record('c1', 'adopted')], 1):
        stratum = _report(records, strata=strata)['strata'][0]
        assert (stratum['shortage'], stratum['surplus']) == (0, surplus)


def test_metrics_are_raw_observations():
    cube = _report(_mixed_records())['strata'][0]
    assert cube['metrics']['m_one'] == {
        'adopted': {'total': 2, 'missing': 0, 'values': [
            {'candidate_id': 'c1', 'value': 5},
            {'candidate_id': 'c9', 'value': 3}]},
        'rejected': {'total': 3, 'missing': 1, 'values': [
            {'candidate_id': 'c2', 'value': -2.5},
            {'candidate_id': 'c4', 'value': 0}]},
    }
    assert cube['metrics']['m_two']['adopted'] == {
        'total': 2, 'missing': 1,
        'values': [{'candidate_id': 'c9', 'value': 4}]}


def test_empty_metric_names_and_reason_codes():
    records = [{**_record('c1', 'adopted'), 'metrics': {}}]
    cube = _report(records, metric_names=[], reason_codes=[])['strata'][0]
    assert cube['metrics'] == {}
    assert _column(cube, 'rejected_by_reason') == [{}] * 5


def test_no_defaults():
    parameters = inspect.signature(selection_funnel_report).parameters
    assert len(parameters) == 8
    for parameter in parameters.values():
        assert parameter.default is inspect.Parameter.empty


def test_input_is_not_mutated_or_shared():
    records, config = _mixed_records(), _config()
    before = deepcopy((records, config))
    report = selection_funnel_report(records, **config)
    assert (records, config) == before
    report['stages'].append('extra')
    report['strata'][0]['values']['shape'] = 'changed'
    report['strata'][0]['metrics']['m_one']['adopted']['values'][0].clear()
    assert (records, config) == before


def test_configured_order_is_kept():
    config = _config()
    for key in 'strata', 'reason_codes', 'metric_names':
        config[key].reverse()
    report = selection_funnel_report(_mixed_records(), **config)
    assert report['stages'] == STAGES
    assert [s['values']['shape'] for s in report['strata']] == ['ball', 'cube']
    first = report['strata'][0]
    assert _column(first, 'stage') == STAGES
    assert list(first['stages'][0]['rejected_by_reason']) == ['r_b', 'r_a']
    assert list(first['metrics']) == ['m_two', 'm_one']


@pytest.mark.parametrize('values', [
    {_Text('shape'): 'cube'}, {_BadEqText('shape'): 'cube'},
    _BadIterDict(shape='cube'),
])
def test_rejects_non_plain_dict_or_keys(values):
    with pytest.raises(ValueError):
        _report([], strata=[{'values': values, 'target': 1}])
    with pytest.raises(ValueError):
        _report([{**_record('c1', 'adopted'), 'values': values}])


_TWO_AXES = [_AXIS, {'axis': 'tone', 'values': ['dim', 'lit']}]
_TWO_AXIS_STRATA = [
    {'values': {'shape': shape, 'tone': tone}, 'target': 1}
    for shape, tone in [('cube', 'dim'), ('cube', 'lit'), ('ball', 'lit')]]


def test_two_axes_ignore_input_key_order():
    records = [
        {**_record('c1', 'adopted', metrics=(1, None)),
         'values': {'tone': 'lit', 'shape': 'ball'}},
        {**_record('c2', 'adopted', metrics=(2, None)),
         'values': {'tone': 'dim', 'shape': 'cube'}},
    ]
    strata = _report(records, axes=_TWO_AXES, strata=_TWO_AXIS_STRATA)[
        'strata']
    assert [s['candidates'] for s in strata] == [1, 0, 1]
    adopted = [s['metrics']['m_one']['adopted']['values'] for s in strata]
    assert [[v['candidate_id'] for v in values]
            for values in adopted] == [['c2'], [], ['c1']]


@pytest.mark.parametrize('overrides', [
    {'axes': []}, {'axes': {'shape': ['cube']}}, {'axes': [_AXIS, _AXIS]},
    {'axes': [{**_AXIS, 'extra': 1}]}, {'axes': [{'axis': 'shape'}]},
    {'axes': [{**_AXIS, 'axis': ' '}]},
    {'axes': [{**_AXIS, 'axis': _Text('shape')}]},
    {'axes': [{**_AXIS, 'values': []}]},
    {'axes': [{**_AXIS, 'values': 'cube'}]},
    {'axes': [{**_AXIS, 'values': ['cube', 'cube']}]},
    {'strata': []}, {'strata': [_STRATUM, _STRATUM]},
    {'strata': [{**_STRATUM, 'extra': 1}]},
    {'strata': [{**_STRATUM, 'target': True}]},
    {'strata': [{**_STRATUM, 'target': -1}]},
    {'strata': [{**_STRATUM, 'target': 1.0}]},
    {'strata': [{**_STRATUM, 'values': {'shape': 'cone'}}]},
    {'strata': [{**_STRATUM, 'values': {}}]}, {'stages': ['s_in']},
    {'stages': STAGES + ['s_in']}, {'stages': set(STAGES)},
    {'stages': STAGES + [_Text('s_more')]}, {'reason_codes': None},
    {'reason_codes': ['r_a', 'r_a']}, {'metric_names': ['']},
    {'metric_names': ['m_one', 'm_one']}, {'teacher_started_stage': 's_done'},
    {'teacher_started_stage': 's_keep'}, {'teacher_started_stage': 's_none'},
    {'teacher_succeeded_stage': 's_none'}, {'teacher_succeeded_stage': None},
])
def test_rejects_bad_config(overrides):
    with pytest.raises(ValueError):
        _report([], **overrides)


_ADOPTED, _PENDING = ('adopted',), ('pending', 's_in')
_REJECTED = ('rejected', 's_begin')


def _metrics(one, two=None):
    return {'metrics': {'m_one': one, 'm_two': two}}


def _at(stage):
    return {'reached_stage': stage}


@pytest.mark.parametrize('base, changes', [
    (_ADOPTED, {'extra': 1}), (_ADOPTED, {'candidate_id': ''}),
    (_ADOPTED, {'candidate_id': _Text('c1')}),
    (_ADOPTED, {'values': {'shape': 'cone'}}),
    (_ADOPTED, {'values': {'shape': 'cube', 'extra': 'x'}}),
    (_ADOPTED, {'is_reserve': 0}), (_ADOPTED, {'disposition': 'dropped'}),
    (_ADOPTED, {'disposition': ['adopted']}), (_ADOPTED, _at('s_done')),
    (_ADOPTED, _at(None)), (_ADOPTED, {'rejection_stage': 's_keep'}),
    (_ADOPTED, {'reason_code': 'r_a'}), (_PENDING, _at('s_keep')),
    (_PENDING, _at(None)), (_PENDING, _at('s_none')),
    (_REJECTED, _at('s_in')), (_REJECTED, _at('s_begin')),
    (_REJECTED, _at('s_done')), (_REJECTED, _at(None)),
    (('rejected', 's_in'), _at('s_in')),
    (_REJECTED, {'rejection_stage': None}),
    (_REJECTED, {'rejection_stage': 's_none'}),
    (_REJECTED, {'reason_code': None}),
    (_REJECTED, {'reason_code': 'r_none'}),
    (('not_started',), _at('s_in')),
    (('not_started',), {'rejection_stage': 's_in'}),
    (('unobserved',), {'reason_code': 'r_a'}),
    (('unobserved',), _metrics(1)), (_ADOPTED, _metrics(True)),
    (_ADOPTED, _metrics(float('nan'))), (_ADOPTED, _metrics(float('inf'))),
    (_ADOPTED, _metrics('1')), (_ADOPTED, {'metrics': {'m_one': 1}}),
    (_ADOPTED, {'metrics': {'m_one': 1, 'm_two': 2, 'm_three': 3}}),
    (_ADOPTED, {'metrics': _BadIterDict(m_one=1, m_two=2)}),
    (_ADOPTED, {'values': {'shape': ['cube']}}),
    (_REJECTED, {'reason_code': ['r_a']}),
])
def test_rejects_bad_record(base, changes):
    with pytest.raises(ValueError):
        _report([{**_record('c1', *base), **changes}])


_NO_REASON = _record('c1', 'adopted')
del _NO_REASON['reason_code']
_TWO = {'axes': _TWO_AXES, 'strata': _TWO_AXIS_STRATA}
_REORDERED = {'values': {'tone': 'dim', 'shape': 'cube'}, 'target': 1}
_BALL = _record('c1', 'adopted', shape='ball')


@pytest.mark.parametrize('records, overrides', [
    # 必須キーの欠落、未宣言の層、層をまたぐ candidate_id 重複
    ([_NO_REASON], {}), ([_BALL], {'strata': [_STRATUM]}),
    ([_record('c1', 'adopted'), _BALL], {}),
    # 2軸: 未宣言の組、キー順だけが違う重複層
    ([{**_BALL, 'values': {'shape': 'ball', 'tone': 'dim'}}], _TWO),
    ([], {**_TWO, 'strata': _TWO_AXIS_STRATA + [_REORDERED]}),
    # records が順序つきの列でない、要素が dict でない
    (set(), {}), ('abc', {}), (b'abc', {}), ({}, {}), (None, {}), ([None], {}),
])
def test_rejects_bad_records(records, overrides):
    with pytest.raises(ValueError):
        _report(records, **overrides)
