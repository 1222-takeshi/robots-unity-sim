"""合成記録と fake 再生で変換・再生・模擬登録照合を確かめる。"""

from copy import deepcopy
import hashlib

import pytest

from so101_rl_env.conversion_check import (check_conversion,
                                           episode_fingerprint)

ORDER = ['observation.state', 'action']
STATE_KEYS = ['q', 'object_pos', 'steps', 'attached', 'grasp_offset',
              'lift_streak', 'lift_achieved', 'released']


def _episode(index, frames=2):
    actions = [[0.1 * (index + 1), 0.0]] * frames
    start = {'q': [1.0, 2.0], 'object_pos': [0.3, 0.0, 0.1],
             'steps': 0, 'attached': True, 'grasp_offset': [0.01, 0.0, 0.0],
             'lift_streak': 7, 'lift_achieved': True, 'released': False}
    final = deepcopy(start)
    final['q'][0] += sum(a[0] for a in actions)
    final['steps'] = frames
    return {'episode_id': f'e{index}', 'instruction': f'do {index}',
            'columns': {'observation.state': [[1.0, 2.0]] * frames,
                        'action': deepcopy(actions)},
            'image_sha256': [hashlib.sha256(
                f'{index}-{t}'.encode()).hexdigest()
                for t in range(frames)],
            'start_state': start, 'final_state': final}


def _replay(start, actions):
    original, final = deepcopy(start), deepcopy(start)
    final['q'][0] += sum(a[0] for a in actions)
    final['steps'] += len(actions)
    start['q'][0] = 999.0  # 写しへの変異が入力へ漏れないことも見る
    return {'start_state': original, 'final_state': final}


def _run(source=None, converted=None, **patch):
    source = [_episode(0), _episode(1, 3)] if source is None else source
    converted = deepcopy(source) if converted is None else converted
    args = {'expected_episode_ids': ['e0', 'e1'],
            'column_order': list(ORDER), 'action_column': 'action',
            'state_keys': list(STATE_KEYS),
            'numeric_tolerance': 1e-9,
            'expected_fingerprints': patch['expected_fingerprints']
            if 'expected_fingerprints' in patch else
            {v['episode_id']: episode_fingerprint(v) for v in converted},
            'registration_mismatches': lambda: [], 'replay': _replay}
    args.update(patch)
    return check_conversion(source, converted, **args)


def test_synthetic_conversion_and_full_state_replay():
    source = [_episode(0), _episode(1, 3)]
    result = _run(source)
    assert (result['episodes'], result['frames']) == (2, 5)
    assert [r['max_replay_final_diff'] for r in result['rows']] == [0.0] * 2
    assert source[0]['start_state']['q'][0] == 1.0


def test_explicit_tolerance_is_the_only_numeric_allowance():
    converted = [_episode(0), _episode(1, 3)]
    converted[0]['columns']['observation.state'][0][0] += 0.25
    assert _run(converted=converted, numeric_tolerance=0.25)['rows'][0][
        'max_column_diff'] == 0.25
    with pytest.raises(ValueError, match='許容値'):
        _run(converted=converted, numeric_tolerance=0.1)


@pytest.mark.parametrize('mutate', [
    lambda c: c.pop(),
    lambda c: c.reverse(),
    lambda c: c[0].update(instruction='other'),
    lambda c: c[0]['image_sha256'].reverse(),
    lambda c: c[0].update(columns=dict(reversed(
        list(c[0]['columns'].items())))),
    lambda c: c[0]['columns']['action'].append([0.0, 0.0]),
    lambda c: c[0]['start_state'].pop('lift_streak'),
    lambda c: c[0]['start_state'].update(lift_streak=0),
    lambda c: c[0]['start_state'].update(attached=1),
    lambda c: c[0].update(extra=1),
])
def test_intentional_differences_are_rejected(mutate):
    converted = [_episode(0), _episode(1, 3)]
    mutate(converted)
    with pytest.raises(ValueError):
        _run(converted=converted)


def test_fingerprint_mismatch_and_column_order_in_fingerprint():
    episode = _episode(0)
    reordered = deepcopy(episode)
    reordered['columns'] = dict(reversed(list(episode['columns'].items())))
    assert episode_fingerprint(episode) != episode_fingerprint(reordered)
    prints = {v['episode_id']: episode_fingerprint(v)
              for v in [_episode(0), _episode(1, 3)]}
    prints['e0'] = '0' * 64
    with pytest.raises(ValueError, match='指紋'):
        _run(expected_fingerprints=prints)


def test_registration_mismatch_stops_before_replay():
    calls = []
    with pytest.raises(ValueError, match='模擬登録'):
        _run(registration_mismatches=lambda: ['code hash'],
             replay=lambda *a: calls.append(a))
    assert calls == []


@pytest.mark.parametrize('replay', [
    lambda s, a: {'start_state': {k: v for k, v in s.items()
                                  if k != 'lift_achieved'},
                  'final_state': s},
    lambda s, a: {'start_state': s, 'final_state': s},
    lambda s, a: {'start_state': s},
])
def test_defaulted_or_wrong_replay_is_rejected(replay):
    with pytest.raises(ValueError):
        _run(replay=replay)


@pytest.mark.parametrize('patch', [
    {'column_order': ['action', 'action']},
    {'action_column': 'missing'},
    {'numeric_tolerance': -1.0},
    {'numeric_tolerance': True},
    {'expected_fingerprints': {}},
    {'registration_mismatches': lambda: 'code hash'},
])
def test_explicit_settings_are_validated(patch):
    with pytest.raises(ValueError):
        _run(**patch)


def test_no_defaults_for_settings():
    with pytest.raises(TypeError):
        check_conversion([_episode(0)], [_episode(0)])


def test_both_sides_missing_state_and_wrong_expected_order():
    source = [_episode(0), _episode(1, 3)]
    for episode in source:
        episode['start_state'].pop('lift_streak')
    with pytest.raises(ValueError, match='状態キー'):
        _run(source)
    with pytest.raises(ValueError):
        _run(expected_episode_ids=['e1', 'e0'])


def test_callback_mutation_and_nonfinite_and_scalar_type():
    source = [_episode(0), _episode(1, 3)]
    converted = deepcopy(source)
    prints = {v['episode_id']: episode_fingerprint(v) for v in converted}

    def mutate():
        source[0]['image_sha256'][0] = converted[0]['image_sha256'][0] = 'x'
        return []
    assert _run(source, converted, expected_fingerprints=prints,
                registration_mismatches=mutate)['episodes'] == 2
    converted = [_episode(0), _episode(1, 3)]
    converted[0]['columns']['action'][0][0] = float('nan')
    with pytest.raises(ValueError, match='有限'):
        _run(converted=converted, expected_fingerprints=prints)
    converted = [_episode(0), _episode(1, 3)]
    converted[0]['start_state']['lift_streak'] = 7.0
    with pytest.raises(ValueError):
        _run(converted=converted)


def test_replay_compared_directly_with_converted_start():
    converted = [_episode(0), _episode(1, 3)]
    converted[0]['start_state']['q'][0] = 1.25
    converted[0]['final_state']['q'][0] += 0.25

    def replay(start, actions):
        result = _replay(start, actions)
        result['start_state']['q'][0] -= 0.5
        return result
    with pytest.raises(ValueError, match='許容値'):
        _run(converted=converted, numeric_tolerance=0.25, replay=replay)
