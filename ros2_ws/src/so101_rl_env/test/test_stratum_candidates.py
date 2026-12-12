"""合成データで層枠と候補順・予備順の検証条件を確かめる。"""

from copy import deepcopy
from unittest.mock import ANY

import pytest

from so101_rl_env import stratum_candidates as sc

A = {'color': 'c1', 'radius': 'r1', 'direction': 'd1'}
B = {'color': 'c1', 'radius': 'r1', 'direction': 'd2'}


def _frames():
    return [dict(A, slots=2, reserve_limit=2),
            dict(B, slots=1, reserve_limit=1)]


def _candidate(index, stratum=A, role='primary', **patch):
    row = dict(stratum, run_id='run', purpose='boards', seed=7,
               draw_order=index, role=role, candidate_id=f'k{index}',
               group_id=f'g{index}', block_pos=[index / 10, 0, 0])
    row.update(patch)
    return row


def test_fixed_order_and_shortage_stay_in_each_stratum():
    # 欠番と入力順の乱れは許し、抽選順で固定する。B の予備で
    # A の不足は埋まらない。
    rows = [_candidate(20, B, 'reserve'), _candidate(10)]
    frames, before = _frames(), deepcopy(rows)
    result = sc.validate_stratum_candidates(iter(frames), iter(rows))
    assert [r['direction'] for r in result] == ['d1', 'd2']
    assert [r['candidate_id'] for r in result[0]['primary']] == ['k10']
    assert result[0]['reserve'] == []
    assert result[0]['primary_shortage'] == 1
    assert result[0]['shortage_after_reserves'] == 1
    assert result[1]['primary'] == []
    assert [r['candidate_id'] for r in result[1]['reserve']] == ['k20']
    assert result[1]['primary_shortage'] == 1
    assert result[1]['shortage_after_reserves'] == 0
    result[0]['primary'][0]['block_pos'][0] = 9
    result[0]['slots'] = 9
    assert rows == before and frames == _frames()


def test_order_within_roles_and_uncovered_shortage():
    rows = [_candidate(5, role='reserve'), _candidate(3, role='reserve'),
            _candidate(4), _candidate(2)]
    result = sc.validate_stratum_candidates(_frames(), rows)
    assert [r['draw_order'] for r in result[0]['primary']] == [2, 4]
    assert [r['draw_order'] for r in result[0]['reserve']] == [3, 5]
    assert result[0]['primary_shortage'] == 0
    assert result[0]['shortage_after_reserves'] == 0
    partial = sc.validate_stratum_candidates(
        _frames(), [_candidate(0, role='reserve')])
    assert (partial[0]['primary_shortage'],
            partial[0]['shortage_after_reserves']) == (2, 1)
    empty = sc.validate_stratum_candidates(_frames(), [])
    assert [(r['primary_shortage'], r['shortage_after_reserves'])
            for r in empty] == [(2, 2), (1, 1)]


def test_draw_order_scope_and_per_candidate_seed():
    # 抽選順の重複判定は層・役割の中だけ。種の一致も要求しない。
    rows = [_candidate(0),
            _candidate(0, B, candidate_id='x', group_id='x',
                       block_pos=[0.5, 0, 0], seed=8),
            _candidate(0, role='reserve', candidate_id='y', group_id='y',
                       block_pos=[0.6, 0, 0])]
    assert sc.validate_stratum_candidates(_frames(), rows)
    with pytest.raises(ValueError):
        sc.validate_stratum_candidates(_frames(), rows[:1] + [
            _candidate(0, candidate_id='z', group_id='z',
                       block_pos=[0.7, 0, 0])])


def test_zero_slots_and_caller_defined_labels():
    frames = [{'color': 'x', 'radius': 'y', 'direction': 'z',
               'slots': 0, 'reserve_limit': 0}]
    assert sc.validate_stratum_candidates(frames, [])[0][
        'primary_shortage'] == 0


@pytest.mark.parametrize('patch', [
    {'slots': -1}, {'slots': 1.0}, {'slots': True},
    {'reserve_limit': -1}, {'reserve_limit': '1'},
    {'color': ''}, {'radius': ' '}, {'direction': 1},
    {'extra': None},
])
def test_invalid_frame(patch):
    frames = _frames()
    frames[0].update(patch)
    with pytest.raises(ValueError):
        sc.validate_stratum_candidates(frames, [])


@pytest.mark.parametrize('frames', [
    [], 'frames', {1, 2}, None, 1, [None],
    [dict(A, slots=1, reserve_limit=0)] * 2,
    [{key: value for key, value in dict(A, slots=1).items()}],
])
def test_invalid_frame_table(frames):
    with pytest.raises(ValueError):
        sc.validate_stratum_candidates(frames, [])


@pytest.mark.parametrize('patch', [
    {'color': 'c2'}, {'radius': 'r2'}, {'direction': 'd3'},
    {'role': 'spare'}, {'role': None}, {'role': ANY},
    {'seed': True}, {'seed': 1.0},
    {'draw_order': -1}, {'draw_order': 1.0}, {'draw_order': True},
    {'run_id': ''}, {'purpose': ' '}, {'candidate_id': 1},
    {'group_id': ''}, {'extra': None},
    {'block_pos': [True, 0, 0]}, {'block_pos': [float('nan'), 0, 0]},
    {'block_pos': (0, 0, 0)}, {'block_pos': [0, 0]},
])
def test_invalid_candidate(patch):
    rows = [_candidate(0, **patch)]
    before = deepcopy(rows)
    with pytest.raises(ValueError):
        sc.validate_stratum_candidates(_frames(), rows)
    assert rows == before


def test_missing_candidate_key():
    row = _candidate(0)
    del row['seed']
    with pytest.raises(ValueError):
        sc.validate_stratum_candidates(_frames(), [row])


@pytest.mark.parametrize('patch', [
    {'candidate_id': 'k0'}, {'group_id': 'g0'},
    # 位置キーは小数9桁丸めで、層が違っても重複を拒否する。
    {'block_pos': [1e-12, 0, 0]},
    {'run_id': 'other'}, {'purpose': 'other'},
])
def test_conflicting_candidates(patch):
    rows = [_candidate(0), _candidate(1, B, **patch)]
    with pytest.raises(ValueError):
        sc.validate_stratum_candidates(_frames(), rows)


@pytest.mark.parametrize('rows', [
    [_candidate(i) for i in range(3)],
    [_candidate(i, role='reserve') for i in range(3)],
    [_candidate(0, B), _candidate(1, B)],
    'candidates', {1, 2}, set(), frozenset(), None, [None],
])
def test_over_limit_or_invalid_candidates(rows):
    with pytest.raises(ValueError):
        sc.validate_stratum_candidates(_frames(), rows)
