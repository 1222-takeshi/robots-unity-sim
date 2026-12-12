"""sidecar 整合照合のテスト（合成記録のみ）。"""

from copy import deepcopy
import sys

import pytest

from so101_rl_env.sidecar_consistency import check_sidecar_consistency

CONFIG = {'sources': ['alpha', 'beta', 'unused'],
          'harvest_sources': ['beta'],
          'state_keys': ['flag', 'scalar', 'name', 'vector']}
STATE = {'flag': True, 'scalar': 0.5, 'name': 'x', 'vector': [0, 1.5]}


def _episode(episode_id, source, frames):
    return {'episode_id': episode_id, 'source': source,
            'instruction': f'task {episode_id}', 'frame_count': frames,
            'fingerprint': 'a' * 64}


def _row(episode, replay=0, original=None):
    return dict(episode, replay_env_step=replay, original_step=original,
                handover_state=None if original is None
                else deepcopy(STATE))


def _data():
    episodes = [_episode('e1', 'alpha', 1), _episode('e2', 'beta', 3),
                _episode('e3', 'beta', 4)]
    rows = [_row(episodes[0], replay=5),
            _row(episodes[1], replay=7, original=7),
            _row(episodes[2], replay=2, original=9)]
    return episodes, rows


def _check(episodes, rows, **overrides):
    return check_sidecar_consistency(episodes, rows,
                                     **dict(CONFIG, **overrides))


def _cell(episodes, frames, handover, steps):
    return {'episodes': episodes, 'frames': frames,
            'handover_rows': handover, 'replay_env_steps': steps}


def test_observations_and_inputs_unchanged():
    episodes, rows = _data()
    config = deepcopy(CONFIG)
    before = deepcopy((episodes, rows, config))
    result = check_sidecar_consistency(episodes, rows, **config)
    assert result == {
        'schema_version': 1, 'episodes': 3, 'frames': 8,
        'sidecar_order_matches': True,
        'by_source': {'alpha': _cell(1, 1, 0, [5]),
                      'beta': _cell(2, 7, 2, [2, 7]),
                      'unused': _cell(0, 0, 0, [])}}
    assert list(result['by_source']) == CONFIG['sources']
    assert (episodes, rows, config) == before


def test_different_order_is_reported():
    episodes, rows = _data()
    result = _check(episodes, rows[::-1])
    assert result['sidecar_order_matches'] is False
    assert result['by_source']['beta']['replay_env_steps'] == [2, 7]


def test_optional_pair_and_duplicate_replay_steps():
    episodes, rows = _data()
    rows[0] = _row(episodes[0], replay=0, original=0)
    rows[2]['replay_env_step'] = 7
    result = _check(episodes, rows)
    assert result['by_source']['alpha']['handover_rows'] == 1
    assert result['by_source']['beta']['replay_env_steps'] == [7]


def test_empty_inputs_and_empty_harvest_sources():
    result = _check([], [], harvest_sources=[])
    assert result['episodes'] == result['frames'] == 0
    assert result['sidecar_order_matches'] is True
    assert result['by_source'] == {
        s: _cell(0, 0, 0, []) for s in CONFIG['sources']}


@pytest.mark.parametrize('key, value', [
    ('sources', []), ('sources', ('alpha', 'beta')),
    ('sources', ['alpha', 'beta', 'alpha']),
    ('sources', ['alpha', 'beta', ' ']), ('sources', ['alpha', 'beta', 1]),
    ('harvest_sources', None), ('harvest_sources', ['beta', 'beta']),
    ('harvest_sources', ['other']), ('harvest_sources', [['beta']]),
    ('state_keys', []), ('state_keys', 'flag'),
    ('state_keys', CONFIG['state_keys'] + ['flag']),
    ('state_keys', CONFIG['state_keys'] + ['']),
])
def test_rejects_bad_config(key, value):
    with pytest.raises(ValueError):
        _check(*_data(), **{key: value})


BAD_COMMON = [
    ('episode_id', ' '), ('episode_id', 1),
    ('instruction', ''), ('instruction', None),
    ('source', 'other'), ('source', ['alpha']),
    ('frame_count', 0), ('frame_count', -1), ('frame_count', 1.0),
    ('frame_count', True),
    ('fingerprint', 'A' * 64), ('fingerprint', 'a' * 63),
    ('fingerprint', 'a' * 64 + '\n'), ('fingerprint', None),
]


@pytest.mark.parametrize('key, value', BAD_COMMON)
@pytest.mark.parametrize('side', [0, 1])
def test_rejects_bad_common_field(side, key, value):
    data = _data()
    data[side][0][key] = value
    with pytest.raises(ValueError):
        _check(*data)


def test_rejects_bool_frame_count_equal_to_one():
    episodes, rows = _data()
    rows[0]['frame_count'] = True
    with pytest.raises(ValueError, match='frame_count'):
        _check(episodes, rows)


@pytest.mark.parametrize('key, value', [
    ('episode_id', 'e9'), ('source', 'unused'), ('instruction', 'other'),
    ('frame_count', 2), ('fingerprint', 'b' * 64),
])
def test_rejects_mismatch(key, value):
    episodes, rows = _data()
    rows[0][key] = value
    with pytest.raises(ValueError):
        _check(episodes, rows)


@pytest.mark.parametrize('mutate', [
    lambda e, r: e.append(deepcopy(e[0])),
    lambda e, r: r.append(deepcopy(r[0])),
    lambda e, r: r.pop(),
    lambda e, r: e.pop(),
    lambda e, r: e[0].pop('source'),
    lambda e, r: e[0].update(extra=1),
    lambda e, r: r[0].pop('original_step'),
    lambda e, r: r[0].update(extra=1),
    lambda e, r: e.__setitem__(0, None),
    lambda e, r: r.__setitem__(0, []),
])
def test_rejects_bad_structure(mutate):
    episodes, rows = _data()
    mutate(episodes, rows)
    with pytest.raises(ValueError):
        _check(episodes, rows)


@pytest.mark.parametrize('side', [0, 1])
def test_rejects_non_list_input(side):
    data = list(_data())
    data[side] = tuple(data[side])
    with pytest.raises(ValueError):
        _check(*data)


@pytest.mark.parametrize('key', ['original_step', 'replay_env_step'])
@pytest.mark.parametrize('value', [-1, 1.0, True, '1'])
def test_rejects_bad_step(key, value):
    episodes, rows = _data()
    rows[1][key] = value
    with pytest.raises(ValueError, match=key):
        _check(episodes, rows)


@pytest.mark.parametrize('index, changes', [
    (1, {'replay_env_step': None}),
    (1, {'original_step': None}),
    (1, {'handover_state': None}),
    (0, {'original_step': 1}),
    (0, {'handover_state': STATE}),
    (1, {'original_step': None, 'handover_state': None}),
])
def test_rejects_missing_values(index, changes):
    episodes, rows = _data()
    rows[index].update(changes)
    with pytest.raises(ValueError):
        _check(episodes, rows)


@pytest.mark.parametrize('state', [
    [], {}, {k: STATE[k] for k in ['flag', 'scalar', 'name']},
    dict(STATE, extra=1),
    *[dict(STATE, scalar=v) for v in (
        float('nan'), float('inf'), float('-inf'), 10 ** 400, None, {})],
    *[dict(STATE, vector=v) for v in (
        [], (1.0,), [float('nan')], [10 ** 400], [True], ['1'], [[1]])],
])
@pytest.mark.parametrize('index', [0, 1])
def test_rejects_bad_state(index, state):
    # 採取必須でないソースでも、存在する状態は同じ基準で確認する
    episodes, rows = _data()
    rows[index].update(original_step=1, handover_state=state)
    with pytest.raises(ValueError, match='handover_state'):
        _check(episodes, rows)


def test_unsorted_sources_and_other_state_keys():
    sources = ['zeta', 'beta', 'omega', 'alpha', 'mid']
    state_keys = ['phase', 'joint_angles']
    episodes = [_episode('k9', 'omega', 2), _episode('c4', 'zeta', 5),
                _episode('a7', 'alpha', 6), _episode('b1', 'omega', 8)]
    rows = [_row(episodes[0], replay=11), _row(episodes[1], replay=3),
            _row(episodes[2], replay=4), _row(episodes[3], replay=1)]
    for row in (rows[0], rows[3]):
        row.update(original_step=6, handover_state={
            'phase': 'grasp', 'joint_angles': [0.25, -1]})
    result = check_sidecar_consistency(
        episodes, rows, sources=sources, harvest_sources=['omega'],
        state_keys=state_keys)
    assert result == {
        'schema_version': 1, 'episodes': 4, 'frames': 21,
        'sidecar_order_matches': True,
        'by_source': {'zeta': _cell(1, 5, 0, [3]),
                      'beta': _cell(0, 0, 0, []),
                      'omega': _cell(2, 10, 2, [1, 11]),
                      'alpha': _cell(1, 6, 0, [4]),
                      'mid': _cell(0, 0, 0, [])}}
    assert list(result['by_source']) == sources


class _Dict(dict):
    pass


class _List(list):
    pass


class _Str(str):
    pass


class _Int(int):
    pass


class _Float(float):
    pass


@pytest.mark.parametrize('key, value', [
    ('sources', _List(CONFIG['sources'])),
    ('sources', [_Str('alpha'), 'beta', 'unused']),
    ('harvest_sources', _List(['beta'])),
    ('harvest_sources', [_Str('beta')]),
    ('state_keys', _List(CONFIG['state_keys'])),
    ('state_keys', [_Str('flag'), 'scalar', 'name', 'vector']),
])
def test_rejects_subclass_in_config(key, value):
    with pytest.raises(ValueError, match=key):
        _check(*_data(), **{key: value})


@pytest.mark.parametrize('side', [0, 1])
def test_rejects_subclass_input_list(side):
    data = list(_data())
    data[side] = _List(data[side])
    with pytest.raises(ValueError, match='list'):
        _check(*data)


@pytest.mark.parametrize('side', [0, 1])
def test_rejects_subclass_record(side):
    data = _data()
    data[side][0] = _Dict(data[side][0])
    with pytest.raises(ValueError, match='キー'):
        _check(*data)


@pytest.mark.parametrize('side', [0, 1])
def test_rejects_subclass_record_key(side):
    data = _data()
    record = data[side][0]
    record[_Str('source')] = record.pop('source')
    with pytest.raises(ValueError, match='キー'):
        _check(*data)


@pytest.mark.parametrize('key, value', [
    ('episode_id', _Str('e1')), ('source', _Str('alpha')),
    ('instruction', _Str('task e1')), ('frame_count', _Int(1)),
    ('fingerprint', _Str('a' * 64)),
])
@pytest.mark.parametrize('side', [0, 1])
def test_rejects_subclass_common_field(side, key, value):
    # 値が等しくても、サブクラスは受け付けない
    data = _data()
    data[side][0][key] = value
    with pytest.raises(ValueError, match=key):
        _check(*data)


@pytest.mark.parametrize('key', ['original_step', 'replay_env_step'])
def test_rejects_subclass_step(key):
    episodes, rows = _data()
    rows[1][key] = _Int(7)
    with pytest.raises(ValueError, match=key):
        _check(episodes, rows)


@pytest.mark.parametrize('state', [
    _Dict(STATE),
    {_Str(k): v for k, v in STATE.items()},
    dict(STATE, name=_Str('x')),
    dict(STATE, scalar=_Int(1)),
    dict(STATE, scalar=_Float(0.5)),
    dict(STATE, vector=_List([0, 1.5])),
    dict(STATE, vector=[_Int(0)]),
    dict(STATE, vector=[_Float(1.5)]),
])
def test_rejects_subclass_state(state):
    episodes, rows = _data()
    rows[1]['handover_state'] = state
    with pytest.raises(ValueError, match='handover_state'):
        _check(episodes, rows)


FLOAT_MAX_INT = int(sys.float_info.max)


@pytest.mark.parametrize('value', [FLOAT_MAX_INT, -FLOAT_MAX_INT])
@pytest.mark.parametrize('key, wrap', [('scalar', False), ('vector', True)])
def test_accepts_int_at_float_limit(key, wrap, value):
    episodes, rows = _data()
    rows[1]['handover_state'][key] = [value] if wrap else value
    assert _check(episodes, rows)['by_source']['beta']['handover_rows'] == 2


@pytest.mark.parametrize('value', [FLOAT_MAX_INT + 1, -FLOAT_MAX_INT - 1])
@pytest.mark.parametrize('key, wrap', [('scalar', False), ('vector', True)])
def test_rejects_int_beyond_float_limit(key, wrap, value):
    episodes, rows = _data()
    rows[1]['handover_state'][key] = [value] if wrap else value
    with pytest.raises(ValueError, match=f'handover_state.{key}'):
        _check(episodes, rows)
