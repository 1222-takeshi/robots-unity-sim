"""合成データで候補順と層別棄却内訳の再構築を確かめる。"""

from copy import deepcopy

import pytest

from so101_rl_env import board_stratum_report as bsr

A = {'color': 'c1', 'radius': 'r1', 'direction': 'd1'}
B = {'color': 'c1', 'radius': 'r1', 'direction': 'd2'}


def _frames():
    return [dict(A, slots=2, reserve_limit=3),
            dict(B, slots=1, reserve_limit=1)]


def _candidate(index, stratum=A, role='primary', **patch):
    row = dict(stratum, run_id='run', purpose='boards', seed=7,
               draw_order=index, role=role, candidate_id=f'k{index}',
               group_id=f'g{index}', block_pos=[index / 100, 0, 0])
    return {**row, **patch}


def _record(row, outcome='adopted', reason='teacher_failed', **patch):
    adopted = outcome == 'adopted'
    child = {
        'instruction_id': 'only', 'template_id': 'train_p1',
        'started': True, 'success': adopted,
        'terminal_state': 'done' if adopted else 'timeout',
        'released': adopted, 'verified': True,
        'not_attempted_reason_code': None,
        'episode_id': f"e-{row['candidate_id']}",
    }
    record = {
        'candidate_id': row['candidate_id'], 'group_id': row['group_id'],
        'retry_number': 0, 'allowed_instruction_ids': ['only'],
        'instructions': [child], 'outcome': outcome,
        'rejection_reason_code': None if adopted else reason,
        'episode_ids': [child['episode_id']],
    }
    return {**record, **patch}


def _config():
    return {'allowed_template_ids': ['train_p1'],
            'terminal_states': ['done', 'timeout'],
            'rejection_reason_codes': ['teacher_failed', 'unverified'],
            'not_attempted_reason_codes': ['board_aborted']}


def _call(frames, rows, records, **overrides):
    return bsr.reconstruct_board_strata(
        frames, rows, records, **{**_config(), **overrides})


def test_order_statuses_and_zero_cells_are_rebuilt_per_stratum():
    primary = [_candidate(1), _candidate(0)]
    reserves = [_candidate(9, role='reserve'),
                _candidate(5, role='reserve', seed=8),
                _candidate(7, role='reserve')]
    other = _candidate(50, B)
    rows = primary + reserves + [other]
    records = [_record(primary[1]),
               _record(primary[0], 'rejected', 'unverified'),
               _record(reserves[1], 'rejected'), _record(other)]
    frames = _frames()
    before = deepcopy((frames, rows, records))
    result = _call(
        iter(frames), iter(rows), iter(records),
        allowed_template_ids=iter(['train_p1']),
        terminal_states=iter(['done', 'timeout']),
        rejection_reason_codes=iter(['unverified', 'teacher_failed']),
        not_attempted_reason_codes=iter(['board_aborted']))
    first, second = result
    # 入力順でなく役割ごとの抽選順。役割間は混ぜない。
    assert [(r['candidate_id'], r['status'], r['rejection_reason_code'])
            for r in first['candidate_order']['primary']] == [
        ('k0', 'adopted', None), ('k1', 'rejected', 'unverified')]
    assert [(r['candidate_id'], r['draw_order'], r['seed'], r['status'])
            for r in first['candidate_order']['reserve']] == [
        ('k5', 5, 8, 'rejected'), ('k7', 7, 7, 'pending'),
        ('k9', 9, 7, 'unused')]
    assert first['counts'] == {'adopted': 1, 'rejected': 2,
                               'pending': 1, 'unused': 1}
    assert list(first['rejection_reason_counts'].items()) == [
        ('unverified', 1), ('teacher_failed', 1)]
    assert (first['primary_registered'], first['reserve_registered'],
            first['remaining_slots'], first['shortage_after_pending'],
            first['primary_registration_shortage'],
            first['reserve_registration_headroom']) == (2, 3, 1, 0, 0, 0)
    # 出現しない理由も層ごとに0件で残る。
    assert second['rejection_reason_counts'] == {
        'teacher_failed': 0, 'unverified': 0}
    assert second['candidate_order']['reserve'] == []
    assert (frames, rows, records) == before


def test_shortage_and_registration_observations():
    # 枠に届く形、登録が薄く不足する形、未登録を区別する。
    rows = [_candidate(n, role='reserve') for n in (5, 7, 9)]
    frames = [dict(A, slots=2, reserve_limit=3)]
    # 通常なし: 待ち2件で枠に届くため未使用は余る。
    report = _call(frames, rows, [])[0]
    assert (report['shortage_after_pending'],
            report['primary_registration_shortage'],
            report['reserve_registration_headroom']) == (0, 2, 0)
    assert report['counts']['unused'] == 1
    sparse = _call([dict(A, slots=3, reserve_limit=1)],
                   [_candidate(5, role='reserve')], [])[0]
    assert (sparse['remaining_slots'], sparse['shortage_after_pending'],
            sparse['primary_registration_shortage'],
            sparse['reserve_registration_headroom']) == (3, 2, 3, 0)
    empty = _call(_frames(), [], [])
    assert [r['shortage_after_pending'] for r in empty] == [2, 1]
    assert [r['reserve_registration_headroom'] for r in empty] == [3, 1]
    assert all(r['counts'] == {'adopted': 0, 'rejected': 0,
                               'pending': 0, 'unused': 0} for r in empty)


def test_shortage_is_not_filled_from_another_stratum():
    primary, reserve = _candidate(0), _candidate(5, role='reserve')
    other = [_candidate(50, B), _candidate(51, B, 'reserve')]
    records = [_record(primary, 'rejected'), _record(reserve, 'rejected'),
               _record(other[0])]
    result = _call(_frames(), [primary, reserve] + other, records)
    assert result[0]['shortage_after_pending'] == 2
    assert result[0]['rejection_reason_counts']['teacher_failed'] == 2
    assert result[1]['counts']['unused'] == 1


def test_partial_adoption_is_rejected_not_counted():
    row = _candidate(0)
    record = _record(row)
    failed = dict(record['instructions'][0], instruction_id='second',
                  success=False, terminal_state='timeout',
                  released=False, episode_id='e-second')
    record = {**record, 'allowed_instruction_ids': ['only', 'second'],
              'instructions': record['instructions'] + [failed],
              'episode_ids': record['episode_ids'] + ['e-second']}
    with pytest.raises(ValueError):
        _call([dict(A, slots=1, reserve_limit=0)], [row], [record])


def test_disallowed_template_and_reason_are_rejected():
    row = _candidate(0)
    frames = [dict(A, slots=1, reserve_limit=0)]
    record = _record(row)
    bad_template = {**record, 'instructions': [
        dict(record['instructions'][0], template_id='train_p2')]}
    with pytest.raises(ValueError):
        _call(frames, [row], [bad_template])
    with pytest.raises(ValueError):
        _call(frames, [row], [_record(row, 'rejected', 'unknown')])


def test_unsettled_primary_and_skipped_reserve_are_rejected():
    primary = [_candidate(0), _candidate(1)]
    reserves = [_candidate(n, role='reserve') for n in (5, 7)]
    frames = [dict(A, slots=2, reserve_limit=2)]
    with pytest.raises(ValueError):
        _call(frames, primary, [_record(primary[0])])
    records = [_record(primary[0]), _record(primary[1], 'rejected'),
               _record(reserves[1])]
    with pytest.raises(ValueError):
        _call(frames, primary + reserves, records)


def test_unknown_record_and_duplicate_config_are_rejected():
    row = _candidate(0)
    frames = [dict(A, slots=1, reserve_limit=0)]
    with pytest.raises(ValueError):
        _call(frames, [row], [_record(row, candidate_id='ghost')])
    with pytest.raises(ValueError):
        _call(frames, [row], [_record(row)],
              rejection_reason_codes=['x', 'x'])
    with pytest.raises(ValueError):
        _call(frames, [row], [_record(row)],
              rejection_reason_codes={'teacher_failed'})


def test_caller_defined_frames_and_zero_slots():
    frames = [{'color': 'x', 'radius': 'y', 'direction': 'z',
               'slots': 0, 'reserve_limit': 1}]
    row = _candidate(3, {'color': 'x', 'radius': 'y', 'direction': 'z'},
                     'reserve')
    report = _call(frames, [row], [])[0]
    assert report['counts']['unused'] == 1
    assert (report['remaining_slots'],
            report['shortage_after_pending']) == (0, 0)
