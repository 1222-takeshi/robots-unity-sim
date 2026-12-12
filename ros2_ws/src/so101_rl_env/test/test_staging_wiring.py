"""合成記録と fake 関数でステージングの接続を確かめる。"""

from copy import deepcopy
from inspect import Parameter, signature

import pytest

from so101_rl_env import staging_wiring
from so101_rl_env.conversion_check import episode_fingerprint
from so101_rl_env.staging_wiring import check_staging


def _episode(episode_id, frames):
    return {
        'episode_id': episode_id,
        'instruction': f'task {episode_id}',
        'columns': {'observation.state': [[0.0]] * frames,
                    'action': [[0.5] for _ in range(frames)]},
        'image_sha256': ['a' * 64] * frames,
        'start_state': {'q': [0.0], 'steps': 0},
        'final_state': {'q': [frames * 0.5], 'steps': frames},
    }


@pytest.fixture
def staging():
    source = [_episode('e2', 2), _episode('e1', 3)]
    converted = deepcopy(source)
    fingerprints = {
        ep['episode_id']: episode_fingerprint(ep) for ep in converted
    }
    rows = [
        {
            'episode_id': 'e2', 'source': 'alpha',
            'instruction': 'task e2', 'frame_count': 2,
            'fingerprint': fingerprints['e2'],
            'original_step': None, 'replay_env_step': 0,
            'handover_state': None,
        },
        {
            'episode_id': 'e1', 'source': 'beta',
            'instruction': 'task e1', 'frame_count': 3,
            'fingerprint': fingerprints['e1'],
            'original_step': 4, 'replay_env_step': 2,
            'handover_state': {'attached': True},
        },
    ]
    calls = {'registration': 0, 'replay': 0}

    def registration_mismatches():
        calls['registration'] += 1
        return []

    def replay(start, actions):
        calls['replay'] += 1
        original = deepcopy(start)
        final = {'q': [start['q'][0] + sum(a[0] for a in actions)],
                 'steps': start['steps'] + len(actions)}
        start['q'][0] = 999.0
        actions[0][0] = 999.0
        return {'start_state': original, 'final_state': final}

    args = {
        'expected_episode_ids': ['e2', 'e1'],
        'column_order': ['observation.state', 'action'],
        'action_column': 'action',
        'state_keys': ['q', 'steps'],
        'numeric_tolerance': 0.0,
        'expected_fingerprints': fingerprints,
        'registration_mismatches': registration_mismatches,
        'replay': replay,
        'source_by_episode': {'e1': 'beta', 'e2': 'alpha'},
        'sources': ['alpha', 'beta', 'unused'],
        'harvest_sources': ['beta'],
        'handover_state_keys': ['attached'],
    }
    return (source, converted, rows), args, calls


def _conversion_row(episode_id, frames):
    return {
        'episode_id': episode_id, 'frames': frames,
        'max_column_diff': 0.0, 'max_start_diff': 0.0,
        'max_replay_final_diff': 0.0,
    }


def _source_summary(episodes, frames, handover_rows, steps):
    return {
        'episodes': episodes, 'frames': frames,
        'handover_rows': handover_rows, 'replay_env_steps': steps,
    }


def test_exact_result_and_unchanged_inputs(staging):
    records, args, calls = staging
    before = deepcopy((records, args))
    result = check_staging(*records, **args)
    assert result == {
        'schema_version': 1,
        'episode_ids': ['e2', 'e1'],
        'conversion': {
            'episodes': 2, 'frames': 5,
            'rows': [_conversion_row('e2', 2), _conversion_row('e1', 3)],
        },
        'sidecar': {
            'schema_version': 1, 'episodes': 2, 'frames': 5,
            'sidecar_order_matches': True,
            'by_source': {
                'alpha': _source_summary(1, 2, 0, [0]),
                'beta': _source_summary(1, 3, 1, [2]),
                'unused': _source_summary(0, 0, 0, []),
            },
        },
    }
    assert calls == {'registration': 1, 'replay': 2}
    result['episode_ids'].reverse()
    assert (records, args) == before


@pytest.mark.parametrize(('change', 'message'), [
    (lambda rows: rows[0].update(fingerprint='b' * 64), r'\.fingerprint'),
    (lambda rows: rows[0].update(instruction='other task'), r'\.instruction'),
    (lambda rows: rows[0].update(frame_count=3), r'\.frame_count'),
    (lambda rows: rows.pop(), 'sidecar行が欠けている'),
    (lambda rows: rows.append(dict(rows[0], episode_id='extra')),
     '対応するエピソードがありません'),
])
def test_sidecar_must_match_converted_episodes(staging, change, message):
    records, args, calls = staging
    change(records[2])
    with pytest.raises(ValueError, match=message):
        check_staging(*records, **args)
    assert calls == {'registration': 1, 'replay': 2}


def test_registration_cannot_change_sidecar_validation(staging):
    records, args, calls = staging
    rows = records[2]
    sources = args['sources']
    rows[0]['instruction'] = 'other task'

    def registration_mismatches():
        calls['registration'] += 1
        rows[0]['instruction'] = 'task e2'
        sources.remove('alpha')
        return []

    args['registration_mismatches'] = registration_mismatches
    with pytest.raises(ValueError, match=r'\.instruction'):
        check_staging(*records, **args)
    assert calls == {'registration': 1, 'replay': 2}


def test_different_sidecar_order_is_reported(staging):
    records, args, _ = staging
    records[2].reverse()
    result = check_staging(*records, **args)
    assert result['episode_ids'] == ['e2', 'e1']
    assert result['sidecar']['sidecar_order_matches'] is False


@pytest.mark.parametrize('mapping', [
    {'e1': 'beta'},
    {'e1': 'beta', 'e2': 'alpha', 'extra': 'alpha'},
    [('e1', 'beta'), ('e2', 'alpha')],
    {'e1': 'beta', 'e2': ' \t'},
    {'e1': 'beta', 'e2': 1},
])
def test_bad_source_mapping_precedes_callbacks(staging, mapping):
    records, args, calls = staging
    args['source_by_episode'] = mapping
    with pytest.raises(ValueError, match='source_by_episode'):
        check_staging(*records, **args)
    assert calls == {'registration': 0, 'replay': 0}


def test_unknown_source_is_rejected_by_sidecar_index(staging):
    records, args, calls = staging
    args['source_by_episode']['e2'] = 'unknown'
    with pytest.raises(ValueError, match=r'episodes\[0\]\.source'):
        check_staging(*records, **args)
    assert calls == {'registration': 1, 'replay': 2}


def test_harvest_requires_handover(staging):
    records, args, _ = staging
    records[2][1].update(original_step=None, handover_state=None)
    with pytest.raises(ValueError, match='採取項目が必須'):
        check_staging(*records, **args)


def test_handover_keys_are_independent_of_full_state_keys(staging):
    records, args, _ = staging
    assert check_staging(*records, **args)['sidecar']['by_source']['beta'][
        'handover_rows'] == 1
    args['handover_state_keys'] = args['state_keys']
    with pytest.raises(ValueError, match=r'\.handover_state'):
        check_staging(*records, **args)


def test_conversion_failure_prevents_sidecar_check(staging, monkeypatch):
    records, args, calls = staging

    def registration_mismatches():
        calls['registration'] += 1
        return ['fake mismatch']

    def unexpected_sidecar(*args, **kwargs):
        pytest.fail('変換照合の失敗後に sidecar 照合が呼ばれた')

    monkeypatch.setattr(staging_wiring, 'check_sidecar_consistency',
                        unexpected_sidecar)
    args['registration_mismatches'] = registration_mismatches
    with pytest.raises(ValueError, match='fake mismatch'):
        check_staging(*records, **args)
    assert calls == {'registration': 1, 'replay': 0}


@pytest.mark.parametrize('episode_ids', [
    ['e1', 'e1'], ('e2', 'e1'), ['e2', ['e1']], [], ['', 'e1'],
])
def test_malformed_episode_ids_are_rejected_by_conversion(staging,
                                                          episode_ids):
    records, args, calls = staging
    args.update(expected_episode_ids=episode_ids, source_by_episode=None)
    with pytest.raises(ValueError, match='expected_episode_ids'):
        check_staging(*records, **args)
    assert calls == {'registration': 0, 'replay': 0}


def test_signature_requires_explicit_config():
    parameters = list(signature(check_staging).parameters.values())
    assert all(p.default is Parameter.empty for p in parameters)
    assert [p.kind for p in parameters[:3]] == [
        Parameter.POSITIONAL_OR_KEYWORD,
    ] * 3
    assert all(p.kind is Parameter.KEYWORD_ONLY for p in parameters[3:])
