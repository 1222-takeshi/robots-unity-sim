"""classification_determinism_report の合成データによるテスト。"""

import copy

import pytest

from so101_rl_env.classification_determinism_report import (
    report_classification_determinism,
)

TASKS = ['t1', 't2', 't3']
LABELS = ['a', 'b']


def _row(task_id, label='a', steps=(5,)):
    return {
        'task_id': task_id,
        'classification': label,
        'harvest_steps': list(steps),
    }


def _case(case_id, *task_ids):
    return {'case_id': case_id, 'task_ids': list(task_ids)}


def _rows():
    return [_row(t) for t in TASKS]


def _report(first=None, second=None, cases=()):
    return report_classification_determinism(
        TASKS,
        LABELS,
        list(cases),
        _rows() if first is None else first,
        _rows() if second is None else second,
    )


def test_identical_passes_have_no_mismatch():
    report = _report()
    assert [t['task_id'] for t in report['tasks']] == TASKS
    assert report['mismatch_task_ids'] == []
    assert report['mismatch_count'] == 0
    assert report['first'] == report['second']
    assert report['first']['record_count'] == 3
    assert report['boundary_cases'] == []


@pytest.mark.parametrize('changed, class_ids, harvest_ids', [
    (_row('t2', 'b'), ['t2'], []),
    (_row('t2', steps=[6]), [], ['t2']),
    (_row('t2', 'b', []), ['t2'], ['t2']),
])
def test_mismatch_kinds(changed, class_ids, harvest_ids):
    report = _report(second=[_row('t1'), changed, _row('t3')])
    assert report['classification_mismatch_task_ids'] == class_ids
    assert report['classification_mismatch_count'] == len(class_ids)
    assert report['harvest_mismatch_task_ids'] == harvest_ids
    assert report['harvest_mismatch_count'] == len(harvest_ids)
    assert report['mismatch_task_ids'] == ['t2']
    assert report['mismatch_count'] == 1


def test_order_only_difference_is_mismatch_with_raw_lists():
    rows = [_row('t1', 'a', [1]), _row('t1', 'b', [2])]
    task = _report(first=rows, second=rows[::-1])['tasks'][0]
    assert task['classification_mismatch'] is True
    assert task['harvest_mismatch'] is True
    assert task['first']['classifications'] == ['a', 'b']
    assert task['second']['classifications'] == ['b', 'a']
    assert task['first']['harvest_steps'] == [1, 2]
    assert task['second']['harvest_steps'] == [2, 1]


def test_unclassified_in_one_or_both_passes():
    report = _report(first=[_row('t1')], second=[_row('t1'), _row('t2')])
    assert report['first']['unclassified_task_ids'] == ['t2', 't3']
    assert report['first']['unclassified_count'] == 2
    assert report['second']['unclassified_task_ids'] == ['t3']
    assert report['classification_mismatch_task_ids'] == ['t2']
    assert report['tasks'][2]['classification_mismatch'] is False


@pytest.mark.parametrize('second_label', ['a', 'b'])
def test_duplicate_classification(second_label):
    report = _report(first=[_row('t1'), _row('t1', second_label)])
    assert report['first']['duplicate_classification_task_ids'] == ['t1']
    assert report['first']['duplicate_classification_count'] == 1
    observed = report['tasks'][0]['first']
    assert observed['classification_count'] == 2
    assert observed['classifications'] == ['a', second_label]


@pytest.mark.parametrize('rows, steps', [
    ([_row('t1', steps=[3, 9])], [3, 9]),
    ([_row('t1', steps=[9]), _row('t1', steps=[3])], [9, 3]),
    ([_row('t1', steps=[4, 4])], [4, 4]),
])
def test_multiple_harvest_keeps_all_steps(rows, steps):
    report = _report(first=rows)
    assert report['tasks'][0]['first']['harvest_steps'] == steps
    assert report['tasks'][0]['first']['harvest_count'] == 2
    assert report['first']['multiple_harvest_task_ids'] == ['t1']
    assert report['first']['multiple_harvest_count'] == 1


def test_no_harvest():
    report = _report(first=[_row('t1', steps=[]), _row('t2', steps=[0])])
    assert report['first']['no_harvest_task_ids'] == ['t1', 't3']
    assert report['first']['no_harvest_count'] == 2


def test_unknown_classification_is_observation():
    rows = [_row('t1', 'z'), _row('t1', 'a'), _row('t1', 'z')]
    report = _report(first=rows)
    observed = report['tasks'][0]['first']
    assert observed['unknown_classifications'] == ['z', 'z']
    assert report['first']['unknown_classification_task_ids'] == ['t1']
    assert report['first']['unknown_classification_count'] == 1


def test_unexpected_rows_are_reported_and_excluded():
    extra = [_row('x2'), _row('x1', 'z'), _row('x2')]
    report = _report(second=_rows() + extra)
    assert report['second']['unexpected_task_ids'] == ['x2', 'x1']
    assert report['second']['unexpected_count'] == 2
    assert report['second']['record_count'] == 6
    assert report['second']['unknown_classification_count'] == 0
    assert [t['task_id'] for t in report['tasks']] == TASKS
    assert report['mismatch_count'] == 0


def test_boundary_case_breakdown():
    second = [_row('t1', 'b'), _row('t2'), _row('t3', 'b', [8])]
    cases = [_case('c1', 't3', 't2', 't1'), _case('c2', 't3'),
             _case('c3', 't2')]
    result = _report(second=second, cases=cases)['boundary_cases']
    assert [c['case_id'] for c in result] == ['c1', 'c2', 'c3']
    assert result[0]['task_ids'] == ['t3', 't2', 't1']
    assert result[0]['classification_mismatch_task_ids'] == ['t3', 't1']
    assert result[0]['harvest_mismatch_task_ids'] == ['t3']
    assert result[0]['mismatch_task_ids'] == ['t3', 't1']
    assert result[0]['mismatch_count'] == 2
    assert result[1]['mismatch_task_ids'] == ['t3']
    assert result[2]['mismatch_count'] == 0


def test_empty_records():
    report = _report(first=[], second=[])
    for name in ('first', 'second'):
        assert report[name]['record_count'] == 0
        assert report[name]['unclassified_task_ids'] == TASKS
        assert report[name]['no_harvest_task_ids'] == TASKS
    assert report['mismatch_count'] == 0


def test_inputs_not_mutated_and_output_independent():
    args = [list(TASKS), list(LABELS), [_case('c1', 't1')], _rows(), _rows()]
    original = copy.deepcopy(args)
    report = report_classification_determinism(*args)
    assert args == original
    report['tasks'][0]['first']['harvest_steps'].append(99)
    report['tasks'][0]['first']['classifications'].append('b')
    report['boundary_cases'][0]['task_ids'].append('t2')
    report['first']['unclassified_task_ids'].append('t1')
    assert args == original
    assert report['tasks'][0]['second']['harvest_steps'] == [5]


def test_tuples_accepted():
    rows = tuple({**_row(t), 'harvest_steps': (5,)} for t in TASKS)
    cases = ({'case_id': 'c1', 'task_ids': ('t1',)},)
    report = report_classification_determinism(
        tuple(TASKS), tuple(LABELS), cases, rows, rows)
    assert report['mismatch_count'] == 0
    assert report['tasks'][2]['second']['harvest_steps'] == [5]
    assert report['boundary_cases'][0]['task_ids'] == ['t1']


class _Text(str):
    __hash__ = None


class _Row(dict):
    def __iter__(self):
        return (k for k in super().__iter__() if k != 'extra')


@pytest.mark.parametrize('overrides', [
    {'first_records': iter(_rows())},
    {'first_records': [{**_row('t1'), 'harvest_steps': iter([5])}]},
    {'expected_task_ids': iter(TASKS)},
    {'first_records': [_Row(_row('t1'), extra=1)]},
    {'boundary_cases': [_Row(_case('c1', 't1'), extra=1)]},
    {'expected_task_ids': [_Text('t1')]},
    {'first_records': [_row('t1', _Text('a'))]},
    {'boundary_cases': [_case(_Text('c1'), 't1')]},
])
def test_iterators_and_subclasses_rejected(overrides):
    with pytest.raises(ValueError):
        report_classification_determinism(**_args(**overrides))


def _args(**overrides):
    args = {
        'expected_task_ids': TASKS,
        'allowed_classifications': LABELS,
        'boundary_cases': [],
        'first_records': [],
        'second_records': [],
    }
    args.update(overrides)
    return args


@pytest.mark.parametrize('name', [
    'expected_task_ids', 'allowed_classifications'])
@pytest.mark.parametrize('value', [
    [], ['a', 'a'], [' '], [''], [1], {'a'}, 'a', None])
def test_invalid_text_lists(name, value):
    with pytest.raises(ValueError):
        report_classification_determinism(**_args(**{name: value}))


@pytest.mark.parametrize('cases', [
    [_case('c1', 'x')],
    [_case('c1', 't1'), _case('c1', 't2')],
    [_case('c1', 't1', 't1')],
    [_case('c1')],
    [_case(' ', 't1')],
    [{'case_id': 'c1', 'task_ids': {'t1'}}],
    [{**_case('c1', 't1'), 'extra': 1}],
    [{'case_id': 'c1'}],
])
def test_invalid_boundary_cases(cases):
    with pytest.raises(ValueError):
        report_classification_determinism(**_args(boundary_cases=cases))


@pytest.mark.parametrize('record', [
    {**_row('t1'), 'extra': 1},
    {'task_id': 't1', 'classification': 'a'},
    _row(' '),
    _row('t1', ' '),
    _row('t1', steps=[True]),
    _row('t1', steps=[-1]),
    _row('t1', steps=[1.0]),
    {**_row('t1'), 'harvest_steps': {1}},
    {**_row('t1'), 'harvest_steps': '1'},
    {**_row('t1'), 'harvest_steps': 1},
])
@pytest.mark.parametrize('name', ['first_records', 'second_records'])
def test_invalid_records(name, record):
    with pytest.raises(ValueError):
        report_classification_determinism(**_args(**{name: [record]}))


@pytest.mark.parametrize('missing', list(_args()))
def test_all_arguments_required(missing):
    args = _args()
    del args[missing]
    with pytest.raises(TypeError):
        report_classification_determinism(**args)
