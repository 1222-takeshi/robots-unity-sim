"""occurrence_frame_step_report の合成データテスト。"""

import inspect

import pytest

from so101_rl_env.occurrence_frame_step_report import (
    occurrence_frame_step_report,
)


def _factory(*keys):
    return lambda *values: dict(zip(keys, values))


_setting = _factory('segment', 'target_count', 'estimated_episode_count')
_candidate = _factory('candidate_id', 'segment')
_episode = _factory('episode_id', 'segment', 'frame_count')
_component = _factory('component_id', 'frame_count')
NO_CANDIDATES = {'candidate_records': [], 'expected_candidate_ids': []}


def _inputs():
    segments = ['zeta'] * 3 + ['alpha'] * 2 + [None] * 2
    ids = [f'c{index}' for index in range(len(segments))]
    return {
        'candidate_records': [
            _candidate(i, s) for i, s in zip(ids, segments)],
        'episode_frame_records': [
            _episode(f'e{i}', segment, frames)
            for i, (segment, frames) in enumerate([
                ('zeta', 13), ('alpha', 8), ('zeta', 7), ('alpha', 5),
                ('zeta', 11),
            ])
        ],
        'expected_candidate_ids': ids,
        'segment_settings': [
            _setting('zeta', 5, 6), _setting('alpha', 1, 3)],
        'candidate_limit': 9,
        'additional_frame_components': [
            _component('x', 3), _component('y', 4)],
        'epochs': 3, 'batch_size': 4,
        'step_rounding_unit': 7, 'step_limit': 83,
    }


def _run(**changes):
    return occurrence_frame_step_report(**{**_inputs(), **changes})


def test_all_parameters_are_required():
    parameters = inspect.signature(occurrence_frame_step_report).parameters
    assert all(p.default is p.empty for p in parameters.values())
    keyword_only = [
        name for name, p in parameters.items() if p.kind == p.KEYWORD_ONLY]
    assert keyword_only == list(_inputs())[2:]


def test_report():
    report = _run()
    zeta, alpha = report.pop('segments')
    assert zeta == {
        'segment': 'zeta', 'occurrence_count': 3,
        'candidate_denominator': 7, 'occurrence_rate': 3 / 7,
        'target_count': 5, 'required_candidates': 12,
        'required_candidates_unavailable_reason': None,
        'candidate_limit': 9, 'required_candidates_minus_candidate_limit': 3,
        'frame_lengths': {
            'episode_count': 3, 'values': [7, 11, 13], 'total': 31,
            'mean': 31 / 3, 'minimum': 7, 'median': 11.0, 'maximum': 13,
        },
        'estimated_episode_count': 6, 'estimated_frames': 62.0,
        'estimated_frames_unavailable_reason': None,
    }
    assert alpha['segment'] == 'alpha'
    assert alpha['required_candidates'] == 4
    assert alpha['required_candidates_minus_candidate_limit'] == -5
    lengths = alpha['frame_lengths']
    assert lengths['mean'] == lengths['median'] == 6.5
    assert alpha['estimated_frames'] == 19.5
    assert report == {
        'candidate_denominator': 7, 'without_segment_count': 2,
        'additional_frame_components': [
            _component('x', 3), _component('y', 4)],
        'additional_frames': 7, 'estimated_total_frames': 88.5,
        'estimated_total_frames_unavailable_segments': [],
        'epochs': 3, 'batch_size': 4, 'step_rounding_unit': 7,
        'estimated_steps': 70, 'step_limit': 83,
        'estimated_steps_minus_step_limit': -13,
    }


@pytest.mark.parametrize('frames, epochs, batch, unit, steps', [
    (70, 1, 5, 7, 14),
    (71, 1, 5, 7, 21),
    # 二進小数のまま計算すると 1 単位多くなる境界
    (50, 1.1, 1, 5, 55),
    (0, 1.1, 7, 11, 0),
])
def test_step_rounding(frames, epochs, batch, unit, steps):
    report = _run(
        segment_settings=[_setting('zeta', 0, 0)],
        **NO_CANDIDATES,
        episode_frame_records=[_episode('e', 'zeta', 1)],
        additional_frame_components=[_component('x', frames)],
        epochs=epochs, batch_size=batch, step_rounding_unit=unit,
        step_limit=5,
    )
    assert report['estimated_steps'] == steps
    assert report['estimated_steps_minus_step_limit'] == steps - 5


def test_fractional_mean_is_kept_exact():
    report = _run(
        segment_settings=[_setting('zeta', 0, 7)],
        **NO_CANDIDATES,
        episode_frame_records=[
            _episode(f'e{i}', 'zeta', n)
            for i, n in enumerate([4, 4, 4, 4, 4, 4, 5])],
        additional_frame_components=[],
        epochs=1, batch_size=29, step_rounding_unit=1,
    )
    assert report['estimated_total_frames'] == 29.0
    assert report['estimated_steps'] == 1


@pytest.mark.parametrize('target, seen, rate, required, reason', [
    (0, ['zeta'], 1.0, 0, None),
    (0, [None], 0.0, None, 'zero_occurrence'),
    (5, [None], 0.0, None, 'zero_occurrence'),
    (0, [], None, None, 'zero_denominator'),
    (5, [], None, None, 'zero_denominator'),
])
def test_zero_cases(target, seen, rate, required, reason):
    ids = [f'c{i}' for i in range(len(seen))]
    report = _run(
        segment_settings=[_setting('zeta', target, 1)],
        candidate_records=[_candidate(i, s) for i, s in zip(ids, seen)],
        expected_candidate_ids=ids, episode_frame_records=[],
    )
    segment = report['segments'][0]
    assert report['candidate_denominator'] == len(seen)
    assert segment['occurrence_rate'] == rate
    assert segment['required_candidates'] == required
    assert segment['required_candidates_unavailable_reason'] == reason
    assert segment['required_candidates_minus_candidate_limit'] == (
        None if required is None else required - 9)


@pytest.mark.parametrize('episodes', [0, 3])
def test_missing_frame_lengths_propagate(episodes):
    report = _run(
        segment_settings=[
            _setting('zeta', 5, 6), _setting('alpha', 1, episodes)],
        episode_frame_records=[_episode('e', 'zeta', 7)],
    )
    zeta, alpha = report['segments']
    assert zeta['estimated_frames'] == 42.0
    assert alpha['frame_lengths'] == {
        'episode_count': 0, 'values': [], 'total': 0, 'mean': None,
        'minimum': None, 'median': None, 'maximum': None,
    }
    assert alpha['estimated_frames'] is None
    reason = alpha['estimated_frames_unavailable_reason']
    assert reason == 'no_frame_length_observations'
    assert report['estimated_total_frames_unavailable_segments'] == ['alpha']
    for key in [
        'estimated_total_frames', 'estimated_steps',
        'estimated_steps_minus_step_limit',
    ]:
        assert report[key] is None


def test_setting_order_is_preserved():
    settings = _inputs()['segment_settings'][::-1]
    report = _run(segment_settings=settings, episode_frame_records=[])
    assert [s['segment'] for s in report['segments']] == ['alpha', 'zeta']
    assert report['estimated_total_frames_unavailable_segments'] == [
        'alpha', 'zeta']


def test_inputs_are_not_mutated_and_output_is_independent():
    inputs = _inputs()
    report = occurrence_frame_step_report(**inputs)
    report['additional_frame_components'][0]['frame_count'] = 999
    report['additional_frame_components'].clear()
    report['segments'][0]['frame_lengths']['values'].clear()
    assert inputs == _inputs()


def test_records_may_be_positional_and_iterators():
    inputs = _inputs()
    records = [
        iter(inputs.pop(name))
        for name in ['candidate_records', 'episode_frame_records']
    ]
    assert occurrence_frame_step_report(*records, **inputs) == _run()


class _Text(str):
    pass


def _rejected(**changes):
    with pytest.raises(ValueError):
        _run(**changes)


SETTINGS, CANDIDATES = 'segment_settings', 'candidate_records'
EPISODES, COMPONENTS = 'episode_frame_records', 'additional_frame_components'
RECORDS = [SETTINGS, CANDIDATES, EPISODES, COMPONENTS]
SEQUENCES = [*RECORDS, 'expected_candidate_ids']


@pytest.mark.parametrize('name', SEQUENCES)
@pytest.mark.parametrize(
    'value', [None, 1, 'ab', b'ab', {}, set(), frozenset({'a'})])
def test_rejects_non_sequences(name, value):
    _rejected(**{name: value})


@pytest.mark.parametrize('name', RECORDS)
@pytest.mark.parametrize('damage', [
    lambda item: {**item, 'unknown': 1},
    lambda item: dict(list(item.items())[1:]),
    lambda item: list(item.items()),
    lambda item: {_Text(key): value for key, value in item.items()},
])
def test_rejects_malformed_records(name, damage):
    first, *rest = _inputs()[name]
    _rejected(**{name: [damage(first), *rest]})


@pytest.mark.parametrize('name', RECORDS)
def test_rejects_duplicate_records(name):
    items = _inputs()[name]
    _rejected(**{name: items + items[:1]})


BAD_COUNTS = [-1, True, 1.0, float('nan'), '1', None]
BAD_FIELDS = [
    (SETTINGS, 'segment', ['', ' ', None, 1, [], _Text('zeta'), 'alpha']),
    (SETTINGS, 'target_count', BAD_COUNTS),
    (SETTINGS, 'estimated_episode_count', BAD_COUNTS),
    (CANDIDATES, 'candidate_id', ['other', 'c1', '', 1, [], _Text('c0')]),
    (CANDIDATES, 'segment', ['other', '', 1, [], {}, _Text('zeta')]),
    (EPISODES, 'episode_id', ['e1', '', 1, [], _Text('e0')]),
    (EPISODES, 'segment', ['other', None, [], _Text('zeta')]),
    (EPISODES, 'frame_count', [0, float('inf'), *BAD_COUNTS]),
    (COMPONENTS, 'component_id', ['y', '', 1, [], _Text('x')]),
    (COMPONENTS, 'frame_count', BAD_COUNTS),
]


@pytest.mark.parametrize('name, key, value', [
    (name, key, value)
    for name, key, values in BAD_FIELDS for value in values
])
def test_rejects_bad_field(name, key, value):
    first, *rest = _inputs()[name]
    _rejected(**{name: [{**first, key: value}, *rest]})


@pytest.mark.parametrize('changes', [
    {'expected_candidate_ids': ['c0']},
    {'expected_candidate_ids': [f'c{i}' for i in range(8)]},
    {'expected_candidate_ids': [f'c{i}' for i in range(7)] + ['c0']},
    {'expected_candidate_ids': [[]]},
    {'expected_candidate_ids': [_Text(f'c{i}') for i in range(7)]},
    {'candidate_records': _inputs()['candidate_records'][1:]},
    {'segment_settings': []},
    # 以下は float で表せない値
    {'episode_frame_records': [
        _episode('a', 'zeta', 10 ** 400), _episode('b', 'alpha', 1)]},
    {'segment_settings': [_setting('zeta', 1, 10 ** 400)],
     'episode_frame_records': [_episode('a', 'zeta', 1)], **NO_CANDIDATES},
    {'additional_frame_components': [_component('x', 10 ** 400)]},
])
def test_rejects_bad_input(changes):
    _rejected(**changes)


LIMITS = ['candidate_limit', 'batch_size', 'step_rounding_unit', 'step_limit']
BAD_EPOCHS = [
    0, 0.0, -1, -0.5, float('nan'), float('inf'), float('-inf'), '1', True,
    None,
]


@pytest.mark.parametrize('name, value', [
    *[(name, v) for name in LIMITS for v in [0, -1, True, 1.0, '1', None]],
    *[('epochs', v) for v in BAD_EPOCHS],
])
def test_rejects_bad_number(name, value):
    _rejected(**{name: value})


def test_huge_integer_epochs_stays_exact():
    assert _run(epochs=10 ** 400)['estimated_steps'] > 10 ** 400


def test_huge_required_candidates_stays_exact():
    target = 2 ** 53 + 1
    report = _run(
        segment_settings=[_setting('zeta', target, 0)],
        candidate_records=[_candidate('c', 'zeta')],
        expected_candidate_ids=['c'], episode_frame_records=[],
    )
    assert report['segments'][0]['required_candidates'] == target
