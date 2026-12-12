"""エピソード来歴の整合照合を合成記録で検証する。"""

from copy import deepcopy
from inspect import Parameter, signature

import pytest

from so101_rl_env.episode_provenance_consistency import (
    check_episode_provenance,
)
from so101_rl_env.sidecar_consistency import check_sidecar_consistency

FIELDS = (
    'candidate_id', 'group_id', 'target_color', 'zone_color', 'template_id',
    'segment', 'subtype', 'placement', 'block_pos', 'draw_seed', 'draw_order',
    'policy_fingerprint', 'renderer_fingerprint', 'definition_fingerprint',
    'teacher_terminal',
)
CONFIG = {
    'sources': ['alpha', 'beta', 'unused'],
    'harvest_sources': ['beta'],
    'state_keys': ['vector'],
    'required_fields_by_source': {
        'alpha': ['candidate_id'], 'beta': ['group_id'], 'unused': [],
    },
    'segments': ['seg_b', 'seg_a', 'seg_c'],
    'subtypes_by_segment': {
        'seg_a': ['sub_b', 'sub_a'], 'seg_b': ['sub_a'], 'seg_c': [],
    },
    'placements': ['place_b', 'place_a'],
    'teacher_terminals': ['term_b', 'term_a'],
}


def _episode(episode_id, source, frames):
    return {'episode_id': episode_id, 'source': source,
            'instruction': f'task {episode_id}', 'frame_count': frames,
            'fingerprint': 'a' * 64}


def _sidecar(episode, replay, original=None):
    return dict(episode, replay_env_step=replay, original_step=original,
                handover_state=None if original is None
                else {'vector': [0, 1.5]})


def _provenance(episode_id, **fields):
    return dict.fromkeys(FIELDS) | {'episode_id': episode_id} | fields


@pytest.fixture
def data():
    episodes = [
        _episode('e1', 'alpha', 1), _episode('e2', 'beta', 3),
        _episode('e3', 'beta', 4), _episode('e4', 'beta', 2),
    ]
    sidecar = [
        _sidecar(episodes[1], 7, 7), _sidecar(episodes[0], 5),
        _sidecar(episodes[2], 2, 9), _sidecar(episodes[3], 2, 8),
    ]
    provenance = [
        _provenance('e4', group_id='g2', policy_fingerprint='z',
                    renderer_fingerprint='a', definition_fingerprint='a'),
        _provenance('e3', candidate_id='c2', group_id='g2',
                    segment='seg_b', subtype='sub_a', policy_fingerprint='a',
                    renderer_fingerprint='z', definition_fingerprint='a'),
        _provenance('e2', candidate_id='c1', group_id='g1',
                    target_color='red', zone_color='blue', template_id='base',
                    segment='seg_a', subtype='sub_a', placement='place_a',
                    teacher_terminal='term_a', block_pos=[0, 1.23456789012, 2],
                    draw_seed=-7, draw_order=0, policy_fingerprint='z',
                    renderer_fingerprint='z', definition_fingerprint='z'),
        _provenance('e1', candidate_id='c1', group_id='g1'),
    ]
    return episodes, sidecar, provenance


def _check(data, **overrides):
    return check_episode_provenance(*data, **dict(CONFIG, **overrides))


def test_observations(data):
    episodes, sidecar, provenance = data
    result = _check(data)
    assert set(result) == {
        'schema_version', 'sidecar', 'episode_ids', 'episodes', 'by_source',
        'episodes_by_candidate_id', 'episodes_by_group_id',
    }
    assert result['schema_version'] == 1
    assert result['sidecar'] == check_sidecar_consistency(
        episodes, sidecar, sources=CONFIG['sources'],
        harvest_sources=CONFIG['harvest_sources'],
        state_keys=CONFIG['state_keys'],
    )
    assert result['sidecar']['sidecar_order_matches'] is False
    assert result['episode_ids'] == ['e1', 'e2', 'e3', 'e4']
    assert result['episodes'] == [
        dict(row, source=episode['source'])
        for row, episode in zip(reversed(provenance), episodes)
    ]
    assert all(list(row) == ['episode_id', 'source', *FIELDS]
               for row in result['episodes'])
    assert list(result['episodes_by_candidate_id'].items()) == [
        ('c1', ['e1', 'e2']), ('c2', ['e3']),
    ]
    assert list(result['episodes_by_group_id'].items()) == [
        ('g1', ['e1', 'e2']), ('g2', ['e3', 'e4']),
    ]

    by_source = result['by_source']
    assert list(by_source) == CONFIG['sources']
    assert [cell['episodes'] for cell in by_source.values()] == [1, 3, 0]
    beta = by_source['beta']
    assert list(beta['field_presence']) == list(FIELDS)
    assert beta['field_presence']['candidate_id'] == {'present': 2, 'none': 1}
    assert beta['field_presence']['group_id'] == {'present': 3, 'none': 0}
    assert beta['field_presence']['draw_order'] == {'present': 1, 'none': 2}
    assert beta['candidate_id_count'] == beta['group_id_count'] == 2
    for field in ('policy', 'renderer', 'definition'):
        assert beta[f'{field}_fingerprints'] == ['a', 'z']
        assert by_source['unused'][f'{field}_fingerprints'] == []
    assert list(beta['segment_counts'].items()) == [
        ('seg_b', 1), ('seg_a', 1), ('seg_c', 0),
    ]
    assert list(beta['subtype_counts']) == CONFIG['segments']
    assert list(beta['subtype_counts']['seg_a'].items()) == [
        ('sub_b', 0), ('sub_a', 1),
    ]
    assert beta['subtype_counts']['seg_b'] == {'sub_a': 1}
    assert beta['subtype_counts']['seg_c'] == {}
    for field, expected in {
        'placement_counts': [('place_b', 0), ('place_a', 1)],
        'teacher_terminal_counts': [('term_b', 0), ('term_a', 1)],
        'target_color_counts': [('red', 1), ('green', 0), ('blue', 0),
                                ('yellow', 0)],
        'zone_color_counts': [('red', 0), ('green', 0), ('blue', 1),
                              ('yellow', 0)],
        'template_counts': [('base', 1), ('train_p1', 0), ('train_p2', 0),
                            ('train_p3', 0), ('eval_e1', 0), ('eval_e2', 0)],
    }.items():
        assert list(beta[field].items()) == expected
        assert list(by_source['unused'][field].items()) == [
            (name, 0) for name, _ in expected
        ]
    unused = by_source['unused']
    assert unused['candidate_id_count'] == unused['group_id_count'] == 0
    assert unused['field_presence'] == dict.fromkeys(
        FIELDS, {'present': 0, 'none': 0},
    )


def test_observations_follow_episode_input_order(data):
    episodes, sidecar, provenance = data
    reordered = [episodes[i] for i in (2, 3, 1, 0)]
    result = _check((reordered, sidecar, provenance))

    assert result['episode_ids'] == ['e3', 'e4', 'e2', 'e1']
    assert [row['episode_id'] for row in result['episodes']] == [
        'e3', 'e4', 'e2', 'e1',
    ]
    assert list(result['episodes_by_candidate_id'].items()) == [
        ('c2', ['e3']), ('c1', ['e2', 'e1']),
    ]
    assert list(result['episodes_by_group_id'].items()) == [
        ('g2', ['e3', 'e4']), ('g1', ['e2', 'e1']),
    ]
    unused = result['by_source']['unused']
    assert list(unused['segment_counts'].items()) == [
        ('seg_b', 0), ('seg_a', 0), ('seg_c', 0),
    ]
    assert [
        (segment, list(counts.items()))
        for segment, counts in unused['subtype_counts'].items()
    ] == [
        ('seg_b', [('sub_a', 0)]),
        ('seg_a', [('sub_b', 0), ('sub_a', 0)]),
        ('seg_c', []),
    ]


def test_required_fields_depend_on_source_config(data):
    _check(data)
    required = dict(CONFIG['required_fields_by_source'],
                    beta=['group_id', 'candidate_id'])
    with pytest.raises(ValueError, match=r'\.candidate_id.*必須'):
        _check(data, required_fields_by_source=required)


def test_empty_vocabularies_and_optional_fields(data):
    episodes, sidecar, _ = data
    provenance = [_provenance(row['episode_id']) for row in episodes]
    result = _check(
        (episodes, sidecar, provenance), segments=[], placements=[],
        teacher_terminals=[], subtypes_by_segment={},
        required_fields_by_source=dict.fromkeys(CONFIG['sources'], []),
    )
    assert result['episodes_by_candidate_id'] == {}
    assert result['episodes_by_group_id'] == {}
    assert result['by_source']['beta']['segment_counts'] == {}


class _StringSubclass(str):
    pass


@pytest.mark.parametrize('change', [
    lambda rows: tuple(rows),
    lambda rows: rows[1:],
    lambda rows: rows + [_provenance('extra')],
    lambda rows: rows + [rows[0]],
    lambda rows: [None] + rows[1:],
    lambda rows: [dict(rows[0], source='beta')] + rows[1:],
    lambda rows: ([{k: v for k, v in rows[0].items() if k != 'subtype'}]
                  + rows[1:]),
    lambda rows: [rows[0] | {1: None}] + rows[1:],
    lambda rows: ([{_StringSubclass(k): v for k, v in rows[0].items()}]
                  + rows[1:]),
])
def test_invalid_row_structure(data, change):
    episodes, sidecar, provenance = data
    with pytest.raises(ValueError):
        _check((episodes, sidecar, change(provenance)))


@pytest.mark.parametrize('field,value', [
    ('episode_id', ' \t'),
    ('candidate_id', ' '),
    ('group_id', 1),
    ('target_color', 'unknown'),
    ('target_color', []),
    ('zone_color', 'unknown'),
    ('template_id', 'unknown'),
    ('segment', 'unknown'),
    ('segment', None),
    ('segment', 'seg_c'),
    ('subtype', 'unknown'),
    ('subtype', []),
    ('placement', 'unknown'),
    ('teacher_terminal', 'unknown'),
    ('block_pos', [0, float('nan'), 0]),
    ('block_pos', [0, 0, float('inf')]),
    ('block_pos', [True, 0, 0]),
    ('block_pos', (0, 0, 0)),
    ('block_pos', [0, 0]),
    ('draw_seed', True),
    ('draw_seed', 1.0),
    ('draw_order', False),
    ('draw_order', -1),
    ('draw_order', 1.0),
    ('policy_fingerprint', '  '),
    ('renderer_fingerprint', ''),
    ('definition_fingerprint', '\t'),
])
def test_invalid_field_value(data, field, value):
    data[2][2][field] = value
    message = 'segment|subtype' if field == 'segment' else field
    with pytest.raises(ValueError, match=message):
        _check(data)


def test_rejects_oversized_block_position(data):
    data[2][2]['block_pos'] = [10**400, 0, 0]
    with pytest.raises(ValueError, match=r'block_pos.*位置が大きすぎます'):
        _check(data)


def test_rejects_subtype_from_another_segment(data):
    data[2][2].update(segment='seg_b', subtype='sub_b')
    with pytest.raises(ValueError, match='subtype'):
        _check(data)


@pytest.mark.parametrize('field,value', [
    ('required_fields_by_source', {'alpha': [], 'beta': []}),
    ('required_fields_by_source', []),
    ('required_fields_by_source', dict(alpha=['episode_id'], beta=[],
                                      unused=[])),
    ('required_fields_by_source', dict(alpha=['unknown'], beta=[], unused=[])),
    ('required_fields_by_source', dict(alpha=['group_id', 'group_id'],
                                      beta=[], unused=[])),
    ('required_fields_by_source', dict(alpha={'group_id'}, beta=[],
                                      unused=[])),
    ('segments', ('seg_a',)),
    ('segments', ['seg_a', 'seg_a']),
    ('segments', [' ']),
    ('segments', [[]]),
    ('placements', [1]),
    ('placements', ['place_a', 'place_a']),
    ('teacher_terminals', 'term_a'),
    ('teacher_terminals', ['term_a', 'term_a']),
    ('subtypes_by_segment', {'seg_a': [], 'seg_b': []}),
    ('subtypes_by_segment', {'seg_a': [], 'seg_b': [], 'seg_c': ('sub_a',)}),
    ('subtypes_by_segment', {'seg_a': [], 'seg_b': ['sub_a', 'sub_a'],
                             'seg_c': []}),
])
def test_invalid_configuration(data, field, value):
    with pytest.raises(ValueError, match=field):
        _check(data, **{field: value})


@pytest.mark.parametrize('changes,message', [
    ({'frame_count': 999}, 'frame_count'),
    ({'original_step': None, 'handover_state': None}, '採取項目'),
])
def test_sidecar_rejection(data, changes, message):
    data[1][0].update(changes)
    with pytest.raises(ValueError, match=message):
        _check(data)
    with pytest.raises(ValueError, match=message):
        _check(data, required_fields_by_source=None)
    data[2][0]['target_color'] = []
    with pytest.raises(ValueError, match=message):
        _check(data)


def test_result_is_independent_of_inputs(data):
    original = deepcopy(data)
    config = deepcopy(CONFIG)
    expected_config = deepcopy(config)
    result = _check(data, **config)
    assert data == original
    assert config == expected_config
    result['episodes'][1]['block_pos'][0] = 99
    result['episodes'][1]['group_id'] = 'changed'
    result['episodes_by_group_id']['g1'].clear()
    result['sidecar']['by_source']['beta']['replay_env_steps'].clear()
    assert data == original
    assert config == expected_config


def test_signature_has_no_defaults():
    parameters = signature(check_episode_provenance).parameters
    assert list(parameters) == ['episodes', 'sidecar_rows', 'provenance_rows',
                                *CONFIG]
    assert all(p.default is Parameter.empty for p in parameters.values())
    assert all(parameters[key].kind is Parameter.KEYWORD_ONLY
               for key in CONFIG)
