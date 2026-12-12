"""合成記録だけで完全状態復元の比較核を確かめる（環境は実行しない）。"""

from copy import deepcopy

import pytest

from so101_rl_env.restore_state_compare import compare_state_restoration

COMPARED = ['q', 'object_pos', 'object_minus_tcp', 'grasp_offset',
            'attached', 'lift_streak', 'lift_achieved', 'released']
TOLERANCES = {k: 1e-6 for k in COMPARED[:4]}


def _state(gripper, attached=False, offset=None):
    offset = [0.0, 0.0, 0.0] if offset is None else offset
    return {'q': [0.1, -0.2, 0.3, 0.0, 0.5, gripper],
            'object_pos': [0.3, 0.05, 0.1],
            'object_minus_tcp': list(offset) if attached
            else [0.04, -0.01, 0.02],
            'grasp_offset': list(offset), 'steps': 42,
            'attached': attached, 'lift_streak': 3 if attached else 0,
            'lift_achieved': attached, 'released': False}


def _sample(sample_id, label, captured, actions):
    restored = deepcopy(captured)
    restored['steps'] = 0

    def trace(start):
        entries, state = [], deepcopy(start)
        for i, action in enumerate(actions):
            state = deepcopy(state)
            state['q'][0] += action[0]
            state['steps'] += 1
            entries.append({'action_index': i, 'state': state,
                            'events': ['step']})
        return entries

    return {'sample_id': sample_id, 'case_label': label,
            'captured': captured, 'restored': restored,
            'replay_frame0': deepcopy(restored),
            'reference_actions': deepcopy(actions),
            'restored_actions': deepcopy(actions),
            'reference_trace': trace(captured),
            'restored_trace': trace(restored)}


def _samples():
    return [
        _sample('a', 'unattached', _state(1.0), [[0.01, 0.0]] * 2),
        _sample('b', 'partially_closed', _state(0.5), []),
        _sample('c', 'attached_nonzero_offset',
                _state(0.0, attached=True,
                       offset=[0.01, -0.02, 0.005]),
                [[-0.02, 0.1], [0.0, 0.0], [0.03, -0.1]])]


def _run(samples=None, **patch):
    args = {'expected_sample_ids': ['a', 'b', 'c'],
            'compared_keys': list(COMPARED), 'excluded_keys': ['steps'],
            'numeric_tolerances': dict(TOLERANCES)}
    args.update(patch)
    return compare_state_restoration(
        _samples() if samples is None else samples, **args)


def test_three_synthetic_cases_and_arbitrary_action_lengths():
    result = _run()
    assert result['samples'] == 3
    assert [r['action_steps'] for r in result['rows']] == [2, 0, 3]
    assert [r['case_label'] for r in result['rows']] == [
        'unattached', 'partially_closed', 'attached_nonzero_offset']
    for row in result['rows']:
        for name in ('captured_vs_restored', 'captured_vs_replay_frame0',
                     'restored_vs_replay_frame0'):
            assert not any(row[name]['numeric_max_abs_diff'].values())
            assert row[name]['exact_mismatch_keys'] == []
            assert row[name]['over_tolerance_keys'] == []
            assert 'steps' not in row[name]['numeric_max_abs_diff']
        assert all(v['events_equal'] for v in row['trace'])
    assert not {'verdict', 'passed', 'accepted'} & set(result)


def test_differences_are_observed_without_a_verdict():
    samples = _samples()
    got = samples[2]['restored']
    got['q'][0] += 2e-6
    got['object_pos'][0] += 5e-7
    got['lift_streak'] += 2
    got['released'] = True
    samples[2]['replay_frame0'] = deepcopy(got)
    samples[2]['restored_trace'][1]['events'] = ['released']
    samples[2]['restored_trace'][1]['state']['q'][0] += 3e-6
    samples[2]['restored_trace'][1]['state']['lift_streak'] += 1
    row = _run(samples)['rows'][2]
    diff = row['captured_vs_restored']
    assert diff['over_tolerance_keys'] == ['q']
    assert diff['exact_mismatch_keys'] == ['lift_streak', 'released']
    assert diff['numeric_max_abs_diff']['lift_streak'] == 2
    assert diff['numeric_max_abs_diff']['object_pos'] == pytest.approx(5e-7)
    assert row['captured_vs_replay_frame0'] == diff
    assert not any(row['restored_vs_replay_frame0']
                   ['numeric_max_abs_diff'].values())
    assert row['trace'][1]['events_equal'] is False
    assert row['trace'][1]['restored_events'] == ['released']
    assert row['trace'][1]['state']['over_tolerance_keys'] == ['q']
    assert row['trace'][1]['state']['exact_mismatch_keys'] == ['lift_streak']
    assert row['trace'][0]['state']['over_tolerance_keys'] == []
    assert row['trace'][0]['state']['exact_mismatch_keys'] == []


def test_clock_is_excluded_only_when_explicitly_configured():
    result = _run(compared_keys=COMPARED + ['steps'], excluded_keys=[])
    diff = result['rows'][0]['captured_vs_restored']
    assert diff['numeric_max_abs_diff']['steps'] == 42
    assert diff['exact_mismatch_keys'] == ['steps']


def test_configuration_has_no_defaults_and_must_partition_state():
    with pytest.raises(TypeError):
        compare_state_restoration(_samples(), expected_sample_ids=['a'],
                                  compared_keys=COMPARED,
                                  excluded_keys=['steps'])
    for patch in ({'compared_keys': COMPARED[:-1]},
                  {'excluded_keys': ['steps', 'q']},
                  {'compared_keys': COMPARED + ['q']},
                  {'expected_sample_ids': ['a', 'c', 'b']},
                  {'expected_sample_ids': ['a', 'b']},
                  {'numeric_tolerances': {k: 1e-6 for k in COMPARED[:3]}},
                  {'numeric_tolerances': {**TOLERANCES, 'steps': 0}},
                  {'numeric_tolerances': {**TOLERANCES, 'q': -1e-6}},
                  {'numeric_tolerances': {**TOLERANCES, 'q': True}},
                  {'numeric_tolerances': {**TOLERANCES, 'q': float('inf')}}):
        with pytest.raises(ValueError):
            _run(**patch)


@pytest.mark.parametrize('mutate', [
    lambda s: s[0]['captured']['q'].__setitem__(0, float('nan')),
    lambda s: s[0]['captured']['q'].__setitem__(0, True),
    lambda s: s[0]['replay_frame0'].__setitem__('q', [0.0] * 5),
    lambda s: s[0]['restored'].__setitem__('attached', 1),
    lambda s: s[0]['restored'].__setitem__('steps', 0.0),
    lambda s: s[0].__setitem__('extra', 1),
    lambda s: s[0]['captured'].pop('released'),
    lambda s: s[0]['restored_actions'][0].__setitem__(0, 0.02),
    lambda s: s[0]['restored_actions'][0].__setitem__(1, 0),
    lambda s: s[0]['reference_actions'][0].__setitem__(0, float('inf')),
    lambda s: s[0]['restored_trace'].pop(),
    lambda s: s[0]['restored_actions'][0].__setitem__(1, -0.0),
    lambda s: s[0]['restored_trace'][0].__setitem__('action_index', 1),
    lambda s: s[0]['restored_trace'][0].__setitem__('events', [1]),
    lambda s: s[0]['restored_trace'][0]['state'].__setitem__('q', []),
    lambda s: s[1].__setitem__('case_label', ' '),
])
def test_structurally_invalid_records_are_rejected(mutate):
    samples = _samples()
    mutate(samples)
    with pytest.raises(ValueError):
        _run(samples)


def test_result_does_not_alias_input_records():
    samples = _samples()
    result = _run(samples)
    result['rows'][0]['trace'][0]['restored_events'].append('x')
    assert samples[0]['restored_trace'][0]['events'] == ['step']
