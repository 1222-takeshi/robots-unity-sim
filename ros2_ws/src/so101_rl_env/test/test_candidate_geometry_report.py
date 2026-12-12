"""合成した座標で候補の幾何観測を検証する。"""

from copy import deepcopy
import math

import pytest

from so101_rl_env import candidate_geometry_report as report


A = {'color': 'c1', 'radius': 'r1', 'direction': 'd1'}
B = {'color': 'c2', 'radius': 'r2', 'direction': 'd2'}
C = {'color': 'c3', 'radius': 'r3', 'direction': 'd3'}


def _frame(stratum=A, slots=1, reserve_limit=0):
    return dict(stratum, slots=slots, reserve_limit=reserve_limit)


def _candidate(index, stratum=A, role='primary', **patch):
    return dict({
        **stratum,
        'run_id': 'run',
        'purpose': 'boards',
        'seed': 7,
        'draw_order': index,
        'role': role,
        'candidate_id': f'k{index}',
        'group_id': f'g{index}',
        'block_pos': [index, 0, 0],
    }, **patch)


def _observe(frames, candidates, **patch):
    options = dict(origin_m=[0, 0, 0], plane_axes=(0, 1), metric='euclidean')
    options.update(patch)
    return report.observe_candidate_geometry(frames, candidates, **options)


def _primary(candidates, **patch):
    return _observe(
        [_frame(slots=len(candidates))], candidates, **patch
    )['strata'][0]['primary']


def _empty_cell(role):
    return {
        'role': role,
        'candidate_count': 0,
        'rows': [],
        'sorted_plane_radius_m': [],
        'min_plane_radius_m': None,
        'max_plane_radius_m': None,
        'min_candidate_ids': [],
        'max_candidate_ids': [],
        'sorted_azimuth_rad': [],
        'sorted_azimuth_deg': [],
        'undefined_azimuth_candidate_ids': [],
    }


def test_exact_report_with_shifted_origin():
    candidate = _candidate(4, block_pos=[1, -2, 8])
    result = _observe([_frame()], [candidate], origin_m=[1, 0, 5])
    assert result == {
        'schema_version': 1,
        'origin_m': [1.0, 0.0, 5.0],
        'plane_axes': [0, 1],
        'metric': 'euclidean',
        'strata': [{
            **_frame(),
            'primary_shortage': 0,
            'shortage_after_reserves': 0,
            'primary': {
                'role': 'primary',
                'candidate_count': 1,
                'rows': [{
                    **A,
                    'candidate_id': 'k4',
                    'group_id': 'g4',
                    'run_id': 'run',
                    'purpose': 'boards',
                    'seed': 7,
                    'draw_order': 4,
                    'role': 'primary',
                    'block_pos': [1.0, -2.0, 8.0],
                    'delta_m': [0.0, -2.0, 3.0],
                    'plane_radius_m': 2.0,
                    'azimuth_rad': -math.pi / 2,
                    'azimuth_deg': -90.0,
                    'absolute_azimuth_rad': math.pi / 2,
                    'absolute_azimuth_deg': 90.0,
                }],
                'sorted_plane_radius_m': [2.0],
                'min_plane_radius_m': 2.0,
                'max_plane_radius_m': 2.0,
                'min_candidate_ids': ['k4'],
                'max_candidate_ids': ['k4'],
                'sorted_azimuth_rad': [-math.pi / 2],
                'sorted_azimuth_deg': [-90.0],
                'undefined_azimuth_candidate_ids': [],
            },
            'reserve': _empty_cell('reserve'),
        }],
    }


def test_stratum_order_role_order_and_shortages():
    frames = [_frame(B, 3, 2), _frame(C), _frame(A, 3)]
    candidates = [
        _candidate(12, A),
        _candidate(9, B, 'reserve'),
        _candidate(2, A),
        _candidate(6, B, 'reserve'),
    ]
    strata = _observe(iter(frames), iter(candidates))['strata']
    assert [row['color'] for row in strata] == ['c2', 'c3', 'c1']
    assert [
        (row['primary_shortage'], row['shortage_after_reserves'])
        for row in strata
    ] == [(3, 1), (1, 1), (1, 1)]
    assert strata[0]['primary'] == _empty_cell('primary')
    assert strata[1]['primary'] == _empty_cell('primary')
    assert strata[1]['reserve'] == _empty_cell('reserve')
    assert strata[2]['reserve'] == _empty_cell('reserve')
    for stratum, role, indices in [
        (strata[0], 'reserve', [6, 9]),
        (strata[2], 'primary', [2, 12]),
    ]:
        cell = stratum[role]
        assert cell['role'] == role
        assert cell['candidate_count'] == 2
        assert [row['draw_order'] for row in cell['rows']] == indices
        assert [row['role'] for row in cell['rows']] == [role, role]


@pytest.mark.parametrize('axes, x, y', [
    ((0, 1), 1, 2),
    ((1, 0), 2, 1),
    ([2, 0], -3, 1),
])
def test_plane_axis_order(axes, x, y):
    result = _observe(
        [_frame()], [_candidate(1, block_pos=[1, 2, -3])], plane_axes=axes,
    )
    row = result['strata'][0]['primary']['rows'][0]
    assert result['plane_axes'] == list(axes)
    assert row['plane_radius_m'] == math.hypot(x, y)
    assert row['azimuth_rad'] == math.atan2(y, x)


@pytest.mark.parametrize('x, y, degrees', [
    (1, 1, 45),
    (-1, 1, 135),
    (-1, -1, -135),
    (1, -1, -45),
    (0.25, 0, 0),
    (0, 0.32, 90),
    (-1, 0, 180),
    (0, -1, -90),
])
def test_angles_and_radii(x, y, degrees):
    row = _primary([_candidate(1, block_pos=[x, y, 0])])['rows'][0]
    assert row['plane_radius_m'] == math.hypot(x, y)
    assert row['azimuth_rad'] == pytest.approx(math.radians(degrees))
    assert row['azimuth_deg'] == pytest.approx(degrees)
    assert row['absolute_azimuth_rad'] == pytest.approx(
        abs(math.radians(degrees))
    )
    assert row['absolute_azimuth_deg'] == pytest.approx(abs(degrees))


def test_plane_origin_coincidences_ties_and_sorted_values():
    candidates = [
        _candidate(9, block_pos=[0, 0, 3]),
        _candidate(8, block_pos=[0, 1, 0]),
        _candidate(7, block_pos=[-2, 0, 0]),
        _candidate(4, block_pos=[0, 0, 0]),
        _candidate(3, block_pos=[0, -2, 0]),
    ]
    cell = _primary(candidates)
    assert cell['sorted_plane_radius_m'] == [0.0, 0.0, 1.0, 2.0, 2.0]
    assert cell['min_plane_radius_m'] == 0.0
    assert cell['max_plane_radius_m'] == 2.0
    assert cell['min_candidate_ids'] == ['k4', 'k9']
    # 抽選順では角度が -90・180・90 度の並びで、ソート済み列と異なる。
    assert cell['max_candidate_ids'] == ['k3', 'k7']
    assert cell['undefined_azimuth_candidate_ids'] == ['k4', 'k9']
    assert cell['sorted_azimuth_rad'] == [-math.pi / 2, math.pi / 2, math.pi]
    assert cell['sorted_azimuth_deg'] == [-90.0, 90.0, 180.0]
    rows = {row['candidate_id']: row for row in cell['rows']}
    for candidate_id, z in [('k4', 0.0), ('k9', 3.0)]:
        row = rows[candidate_id]
        assert row['delta_m'] == [0.0, 0.0, z]
        assert row['plane_radius_m'] == 0.0
        assert row['azimuth_rad'] is None
        assert row['azimuth_deg'] is None
        assert row['absolute_azimuth_rad'] is None
        assert row['absolute_azimuth_deg'] is None


def test_raw_precision():
    position = [1.2e-10, 0.0, 0.0]
    row = _primary([_candidate(1, block_pos=position)])['rows'][0]
    assert row['block_pos'] == row['delta_m'] == position
    assert row['plane_radius_m'] == position[0]


def test_negative_zero():
    result = _observe(
        [_frame()], [_candidate(1, block_pos=[-1, -0.0, -0.0])],
        origin_m=[-0.0, 0.0, -0.0],
    )
    row = result['strata'][0]['primary']['rows'][0]
    zeros = result['origin_m'] + row['block_pos'][1:] + row['delta_m'][1:]
    for value in zeros:
        assert value == 0.0
        assert math.copysign(1, value) == 1
    assert row['azimuth_rad'] == math.pi


@pytest.mark.parametrize('origin', [
    [0, 0], (0, 0, 0), [True, 0, 0], ['0', 0, 0],
    [float('nan'), 0, 0], [float('inf'), 0, 0], [1e308, 0, 0],
])
def test_invalid_origin(origin):
    with pytest.raises(ValueError):
        _observe([_frame()], [], origin_m=origin)


@pytest.mark.parametrize('axes', [
    {0, 1}, '01', [0], [0, 1, 2], [0, 0], [0, 3], [-1, 0],
    [False, 1], [0.0, 1],
])
def test_invalid_plane_axes(axes):
    with pytest.raises(ValueError):
        _observe([_frame()], [], plane_axes=axes)


@pytest.mark.parametrize('metric', ['manhattan', None, ['euclidean']])
def test_invalid_metric(metric):
    with pytest.raises(ValueError):
        _observe([_frame()], [], metric=metric)


@pytest.mark.parametrize('frames, candidates', [
    ([_frame()], [_candidate(1, B)]),
    ([_frame(slots=2)], [_candidate(1), _candidate(2, candidate_id='k1')]),
    ([_frame()], [_candidate(1), _candidate(2)]),
    ([], []),
])
def test_candidate_validation_propagates(frames, candidates):
    with pytest.raises(ValueError):
        _observe(frames, candidates)


def test_huge_candidate_coordinate_is_rejected():
    # 幾何引数より先に候補検証を通すため、計量が不正でも候補側で落ちる。
    # 既存検証が丸めで溢れる大きさを拒否し、非有限の差や半径は届かない。
    candidate = _candidate(1, block_pos=[1e308, 0, 0])
    with pytest.raises(ValueError, match='有限ではありません'):
        _observe([_frame()], [candidate], metric='manhattan')


def test_result_mutation_isolated_from_inputs_and_other_rows():
    frames = [_frame(slots=2, reserve_limit=1)]
    candidates = [_candidate(1), _candidate(2)]
    origin = [0, 0, 0]
    axes = [0, 1]
    inputs = (frames, candidates, origin, axes)
    snapshot = deepcopy(inputs)
    result = _observe(frames, candidates, origin_m=origin, plane_axes=axes)
    assert inputs == snapshot

    stratum = result['strata'][0]
    first, second = stratum['primary']['rows']
    second_snapshot = deepcopy(second)
    stratum['color'] = 'changed'
    first['block_pos'][0] = 100
    assert first['delta_m'] == [1.0, 0.0, 0.0]
    first['delta_m'][1] = 100
    result['origin_m'][0] = 100
    result['plane_axes'].reverse()
    stratum['primary']['undefined_azimuth_candidate_ids'].append('k1')
    assert stratum['reserve'] == _empty_cell('reserve')
    assert second == second_snapshot
    assert inputs == snapshot


def test_geometry_parameters_are_required_and_keyword_only():
    with pytest.raises(TypeError):
        report.observe_candidate_geometry([_frame()], [])
    with pytest.raises(TypeError):
        report.observe_candidate_geometry(
            [_frame()], [], [0, 0, 0], (0, 1), 'euclidean'
        )
