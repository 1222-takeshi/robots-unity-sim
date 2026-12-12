"""合成記録と fake 関数でステージングと来歴の接続を確かめる。"""

from copy import deepcopy
from inspect import Parameter, signature

import pytest

from so101_rl_env import (
    episode_provenance_consistency,
    staging_provenance_wiring,
    staging_wiring,
)
from so101_rl_env.conversion_check import episode_fingerprint
from so101_rl_env.episode_provenance_consistency import (
    check_episode_provenance,
)
from so101_rl_env.staging_provenance_wiring import check_staging_provenance
from so101_rl_env.staging_wiring import check_staging

FIELDS = (
    'candidate_id', 'group_id', 'target_color', 'zone_color', 'template_id',
    'segment', 'subtype', 'placement', 'block_pos', 'draw_seed', 'draw_order',
    'policy_fingerprint', 'renderer_fingerprint', 'definition_fingerprint',
    'teacher_terminal',
)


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


def _provenance(episode_id, **fields):
    return dict.fromkeys(FIELDS) | {'episode_id': episode_id} | fields


@pytest.fixture
def staging():
    source = [_episode('e2', 2), _episode('e1', 3)]
    converted = deepcopy(source)
    fingerprints = {
        ep['episode_id']: episode_fingerprint(ep) for ep in converted
    }
    sidecar = [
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
    # 来歴行はエピソードと逆順にする。
    provenance = [
        _provenance('e1', candidate_id='c1', group_id='g1'),
        _provenance('e2', candidate_id='c2', group_id='g1',
                    target_color='red', zone_color='blue', template_id='base',
                    segment='seg_a', subtype='sub_a', placement='place_a',
                    block_pos=[0, 1, 2], teacher_terminal='term_a'),
    ]
    calls = {'registration': 0, 'replay': 0}

    def registration_mismatches():
        calls['registration'] += 1
        return []

    def replay(start, actions):
        calls['replay'] += 1
        final = {'q': [start['q'][0] + sum(a[0] for a in actions)],
                 'steps': start['steps'] + len(actions)}
        return {'start_state': deepcopy(start), 'final_state': final}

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
        'required_fields_by_source': {
            'alpha': ['candidate_id'], 'beta': ['group_id'], 'unused': [],
        },
        'segments': ['seg_a'],
        'subtypes_by_segment': {'seg_a': ['sub_a']},
        'placements': ['place_a'],
        'teacher_terminals': ['term_a'],
    }
    return (source, converted, sidecar, provenance), args, calls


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


def test_result_and_unchanged_inputs(staging):
    records, args, calls = staging
    before = deepcopy((records, args))
    result = check_staging_provenance(*records, **args)

    assert set(result) == {
        'schema_version', 'episode_ids', 'conversion', 'provenance',
    }
    assert result['schema_version'] == 1
    assert result['episode_ids'] == ['e2', 'e1']
    assert result['conversion'] == {
        'episodes': 2, 'frames': 5,
        'rows': [_conversion_row('e2', 2), _conversion_row('e1', 3)],
    }
    provenance = result['provenance']
    assert set(provenance) == {
        'schema_version', 'sidecar', 'episode_ids', 'episodes', 'by_source',
        'episodes_by_candidate_id', 'episodes_by_group_id',
    }
    assert provenance['sidecar'] == {
        'schema_version': 1, 'episodes': 2, 'frames': 5,
        'sidecar_order_matches': True,
        'by_source': {
            'alpha': _source_summary(1, 2, 0, [0]),
            'beta': _source_summary(1, 3, 1, [2]),
            'unused': _source_summary(0, 0, 0, []),
        },
    }
    rows = records[3]
    assert provenance['episode_ids'] == ['e2', 'e1']
    assert provenance['episodes'] == [
        dict(rows[1], source='alpha'), dict(rows[0], source='beta'),
    ]
    assert list(provenance['by_source']) == ['alpha', 'beta', 'unused']
    assert [v['episodes'] for v in provenance['by_source'].values()] == [
        1, 1, 0,
    ]
    assert provenance['episodes_by_candidate_id'] == {
        'c2': ['e2'], 'c1': ['e1'],
    }
    assert provenance['episodes_by_group_id'] == {'g1': ['e2', 'e1']}
    assert calls == {'registration': 1, 'replay': 2}

    result['episode_ids'].reverse()
    provenance['episodes'][0]['block_pos'][0] = 99
    assert (records, args) == before


def test_sidecar_is_checked_exactly_once(staging, monkeypatch):
    records, args, calls = staging
    original = episode_provenance_consistency.check_sidecar_consistency
    checked = []

    def counting(*args, **kwargs):
        checked.append(True)
        return original(*args, **kwargs)

    def unexpected(*args, **kwargs):
        pytest.fail('来歴照合の外で sidecar 照合が呼ばれた')

    monkeypatch.setattr(episode_provenance_consistency,
                        'check_sidecar_consistency', counting)
    monkeypatch.setattr(staging_wiring, 'check_sidecar_consistency',
                        unexpected)
    check_staging_provenance(*records, **args)
    assert len(checked) == 1
    assert calls == {'registration': 1, 'replay': 2}


@pytest.mark.parametrize(('change', 'message'), [
    (lambda rows: rows[0].update(fingerprint='b' * 64), r'\.fingerprint'),
    (lambda rows: rows[0].update(instruction='other task'), r'\.instruction'),
    (lambda rows: rows[0].update(frame_count=3), r'\.frame_count'),
    # 有効なソース名でも source_by_episode と食い違えば拒否する。
    (lambda rows: rows[0].update(source='unused'),
     r'\.sourceがエピソードと一致しません'),
])
def test_sidecar_mismatch_is_found_after_callbacks(staging, change, message):
    records, args, calls = staging
    change(records[2])
    with pytest.raises(ValueError, match=message):
        check_staging_provenance(*records, **args)
    assert calls == {'registration': 1, 'replay': 2}


@pytest.mark.parametrize(('change', 'message'), [
    (lambda rows: rows.pop(), '来歴行が欠けている'),
    (lambda rows: rows.append(_provenance('extra')),
     '対応するエピソードがありません'),
    (lambda rows: rows.append(dict(rows[0])), 'episode_idが重複'),
    (lambda rows: rows[0].update(group_id=None), r'\.group_id.*必須'),
    (lambda rows: rows[1].update(placement='unknown'), r'\.placement'),
])
def test_provenance_failure_is_found_after_callbacks(staging, change,
                                                     message):
    records, args, calls = staging
    change(records[3])
    with pytest.raises(ValueError, match=message):
        check_staging_provenance(*records, **args)
    assert calls == {'registration': 1, 'replay': 2}


@pytest.mark.parametrize('callback', ['registration_mismatches', 'replay'])
def test_callback_cannot_corrupt_validation_inputs(staging, callback):
    records, args, calls = staging
    expected = check_staging_provenance(*records, **args)
    calls.update(registration=0, replay=0)
    original = args[callback]

    def corrupting(*values):
        result = original(*values)
        source, converted, sidecar, provenance = records
        for episode in source + converted:
            episode['instruction'] = 'changed'
        for row in sidecar + provenance:
            row.clear()
        sidecar.clear()
        provenance.clear()
        # 入れ子の list は外側を残したまま、その場で書き換える。
        for fields in args['required_fields_by_source'].values():
            fields.append('draw_seed')
        for subtypes in args['subtypes_by_segment'].values():
            subtypes.clear()
        # 複製されずに使われれば照合が失敗する変更にする。
        args['column_order'].append('unknown')
        args['state_keys'].append('unknown')
        args['handover_state_keys'].append('unknown')
        args['harvest_sources'].append('alpha')
        for key in (
            'expected_episode_ids', 'expected_fingerprints',
            'source_by_episode', 'sources', 'segments', 'placements',
            'teacher_terminals',
        ):
            args[key].clear()
        return result

    args[callback] = corrupting
    assert check_staging_provenance(*records, **args) == expected
    assert records[2] == records[3] == []
    assert calls == {'registration': 1, 'replay': 2}


@pytest.mark.parametrize(('break_input', 'repair', 'message'), [
    (lambda records, args: records[2][0].update(instruction='other task'),
     lambda records, args: records[2][0].update(instruction='task e2'),
     r'\.instruction'),
    (lambda records, args: records[3][0].update(group_id=None),
     lambda records, args: records[3][0].update(group_id='g1'),
     r'\.group_id.*必須'),
    (lambda records, args: args['placements'].clear(),
     lambda records, args: args['placements'].append('place_a'),
     r'\.placement'),
])
def test_callback_cannot_repair_validation_inputs(staging, break_input,
                                                  repair, message):
    records, args, calls = staging
    break_input(records, args)

    def registration_mismatches():
        calls['registration'] += 1
        repair(records, args)
        return []

    args['registration_mismatches'] = registration_mismatches
    with pytest.raises(ValueError, match=message):
        check_staging_provenance(*records, **args)
    assert calls == {'registration': 1, 'replay': 2}


def test_conversion_failure_prevents_provenance_check(staging, monkeypatch):
    records, args, calls = staging
    records[3].clear()

    def registration_mismatches():
        calls['registration'] += 1
        return ['fake mismatch']

    def unexpected(*args, **kwargs):
        pytest.fail('変換照合の失敗後に来歴照合が呼ばれた')

    monkeypatch.setattr(staging_provenance_wiring, 'check_episode_provenance',
                        unexpected)
    args['registration_mismatches'] = registration_mismatches
    with pytest.raises(ValueError, match='fake mismatch'):
        check_staging_provenance(*records, **args)
    assert calls == {'registration': 1, 'replay': 0}


@pytest.mark.parametrize('mapping', [
    {'e1': 'beta'},
    {'e1': 'beta', 'e2': 'alpha', 'extra': 'alpha'},
])
def test_bad_source_mapping_precedes_callbacks(staging, mapping):
    records, args, calls = staging
    args['source_by_episode'] = mapping
    with pytest.raises(ValueError, match='source_by_episode'):
        check_staging_provenance(*records, **args)
    assert calls == {'registration': 0, 'replay': 0}


@pytest.mark.parametrize('check', [check_staging, check_staging_provenance])
def test_bad_source_mapping_precedes_snapshot(staging, check):
    records, args, calls = staging

    class Uncopyable:
        def __deepcopy__(self, memo):
            raise RuntimeError('複製できない')

    records[2].append(Uncopyable())
    args['source_by_episode'] = {}
    values = dict(zip(
        ('source', 'converted', 'sidecar_rows', 'provenance_rows'), records,
    )) | args
    accepted = {key: values[key] for key in signature(check).parameters}
    with pytest.raises(ValueError, match='source_by_episode'):
        check(**accepted)
    assert calls == {'registration': 0, 'replay': 0}


def test_registration_precedes_replays(staging):
    records, args, _ = staging
    order = []
    registration, replay = args['registration_mismatches'], args['replay']

    def recording_registration():
        order.append('registration')
        return registration()

    def recording_replay(*values):
        order.append('replay')
        return replay(*values)

    args['registration_mismatches'] = recording_registration
    args['replay'] = recording_replay
    check_staging_provenance(*records, **args)
    assert order == ['registration', 'replay', 'replay']


def test_signature_requires_explicit_config():
    parameters = signature(check_staging_provenance).parameters
    assert all(p.default is Parameter.empty for p in parameters.values())
    values = list(parameters.values())
    assert all(p.kind is Parameter.POSITIONAL_OR_KEYWORD for p in values[:4])
    assert all(p.kind is Parameter.KEYWORD_ONLY for p in values[4:])
    # 引き継ぎ状態キーは handover_state_keys として一度だけ受け取る。
    provenance = set(signature(check_episode_provenance).parameters)
    assert set(parameters) == (
        set(signature(check_staging).parameters)
        | (provenance - {'episodes'})
    )
