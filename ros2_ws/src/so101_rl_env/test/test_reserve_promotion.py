"""合成データで同層予備の繰り上げ条件を確かめる。"""

from copy import deepcopy

import pytest

from so101_rl_env import reserve_promotion as rp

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


def _record(row, outcome='adopted', **patch):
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
        'rejection_reason_code': None if adopted else 'teacher_failed',
        'episode_ids': [child['episode_id']],
    }
    return {**record, **patch}


def _config():
    return {'allowed_template_ids': ['train_p1'],
            'terminal_states': ['done', 'timeout'],
            'rejection_reason_codes': ['teacher_failed'],
            'not_attempted_reason_codes': ['board_aborted']}


def _call(frames, rows, records, **overrides):
    return rp.promote_reserves(frames, rows, records,
                               **{**_config(), **overrides})


def _ids(rows):
    return [row['candidate_id'] for row in rows]


def _full_b():
    row = _candidate(50, B)
    return [row], [_record(row)]


def test_rejected_primary_promotes_next_reserve_in_draw_order():
    rows = [_candidate(1), _candidate(0), _candidate(9, role='reserve'),
            _candidate(5, role='reserve', seed=8),
            _candidate(7, role='reserve')]
    records = [_record(rows[1]), _record(rows[0], 'rejected')]
    extra, extra_records = _full_b()
    frames, before = _frames(), deepcopy((rows, records))
    result = _call(iter(frames), iter(rows + extra),
                   iter(records + extra_records))
    first = result[0]
    assert _ids(first['adopted']) == ['k0']
    assert _ids(first['rejected']) == ['k1']
    # 入力順でなく抽選順昇順。待ちは採用に数えない。
    assert _ids(first['pending_reserves']) == ['k5']
    assert _ids(first['unused_reserves']) == ['k7', 'k9']
    assert (first['remaining_slots'],
            first['shortage_after_pending']) == (1, 0)
    first['adopted'][0]['block_pos'][0] = 9
    assert (rows, records) == before and frames == _frames()


def test_settled_reserves_are_consumed_before_the_next_one():
    primary = [_candidate(0), _candidate(1)]
    reserves = [_candidate(n, role='reserve') for n in (5, 7, 9)]
    extra, extra_records = _full_b()
    rows = primary + reserves + extra
    records = [_record(primary[0]), _record(primary[1], 'rejected'),
               _record(reserves[0], 'rejected')] + extra_records
    first = _call(_frames(), rows, records)[0]
    assert _ids(first['rejected']) == ['k1', 'k5']
    assert _ids(first['pending_reserves']) == ['k7']
    filled = _call(_frames(), rows, records[:-1]
                   + [_record(reserves[1])] + extra_records)[0]
    assert _ids(filled['adopted']) == ['k0', 'k7']
    assert filled['pending_reserves'] == []
    assert _ids(filled['unused_reserves']) == ['k9']
    assert (filled['remaining_slots'],
            filled['shortage_after_pending']) == (0, 0)


def test_registration_shortage_and_multiple_pending():
    reserves = [_candidate(n, role='reserve') for n in (9, 5, 7)]
    extra, extra_records = _full_b()
    first = _call(_frames(), reserves + extra, extra_records)[0]
    assert first['adopted'] == []
    assert _ids(first['pending_reserves']) == ['k5', 'k7']
    assert (first['remaining_slots'],
            first['shortage_after_pending']) == (2, 0)
    empty = _call(_frames(), [], [])
    assert [(r['remaining_slots'], r['shortage_after_pending'])
            for r in empty] == [(2, 2), (1, 1)]


def test_shortage_stays_in_its_stratum_and_is_reported():
    # A は予備を使い切っても不足し、B の未使用予備では埋まらない。
    primary, reserve = _candidate(0), _candidate(5, role='reserve')
    other = [_candidate(50, B), _candidate(51, B, 'reserve')]
    rows = [primary, reserve] + other
    records = [_record(primary, 'rejected'), _record(reserve, 'rejected'),
               _record(other[0])]
    result = _call(_frames(), rows, records)
    assert (result[0]['remaining_slots'],
            result[0]['shortage_after_pending']) == (2, 2)
    assert result[0]['pending_reserves'] == []
    assert _ids(result[1]['unused_reserves']) == ['k51']
    # 待ちがすべて採用されても残る不足も隠さない。
    waiting = _call(_frames(), rows, records[:1] + records[2:])[0]
    assert _ids(waiting['pending_reserves']) == ['k5']
    assert (waiting['remaining_slots'],
            waiting['shortage_after_pending']) == (2, 1)


def test_zero_slots_and_caller_defined_values():
    frames = [{'color': 'x', 'radius': 'y', 'direction': 'z',
               'slots': 0, 'reserve_limit': 1}]
    reserve = _candidate(0, {k: frames[0][k] for k in
                             ('color', 'radius', 'direction')}, 'reserve')
    result = _call(frames, [reserve], [])[0]
    assert _ids(result['unused_reserves']) == ['k0']
    assert result['shortage_after_pending'] == 0
    with pytest.raises(ValueError):
        _call(frames, [reserve], [_record(reserve, 'rejected')])


@pytest.mark.parametrize('missing', list(_config()))
def test_configuration_has_no_defaults(missing):
    config = {k: v for k, v in _config().items() if k != missing}
    with pytest.raises(TypeError):
        rp.promote_reserves(_frames(), [], [], **config)


def _settled():
    rows = [_candidate(0), _candidate(1),
            _candidate(5, role='reserve'), _candidate(7, role='reserve')]
    extra, extra_records = _full_b()
    return rows + extra, [_record(rows[0]),
                          _record(rows[1], 'rejected')] + extra_records


@pytest.mark.parametrize('change', [
    'primary_unsettled', 'unknown_candidate', 'group_mismatch',
    'unsettled_outcome', 'duplicate_record', 'skipped_reserve',
    'reserve_after_full', 'rejected_reserve_after_full',
    'second_reserve_after_fill', 'unknown_reason_code',
])
def test_inconsistent_or_unsettled_inputs_are_rejected(change):
    rows, records = _settled()
    if change == 'primary_unsettled':
        records = records[1:]
    elif change == 'unknown_candidate':
        records.append(_record(_candidate(90)))
    elif change == 'group_mismatch':
        records[0] = {**records[0], 'group_id': 'other'}
    elif change == 'unsettled_outcome':
        records[0] = {**records[0], 'outcome': 'pending'}
    elif change == 'duplicate_record':
        records.append(deepcopy(records[0]))
    elif change == 'skipped_reserve':
        records.append(_record(rows[3]))
    elif change in ('reserve_after_full', 'rejected_reserve_after_full'):
        records[1] = _record(rows[1])
        records.append(_record(
            rows[2], 'adopted' if change == 'reserve_after_full'
            else 'rejected'))
    elif change == 'second_reserve_after_fill':
        records += [_record(rows[2]), _record(rows[3], 'rejected')]
    else:
        records[1] = {**records[1], 'rejection_reason_code': 'other'}
    with pytest.raises(ValueError):
        _call(_frames(), rows, records)


@pytest.mark.parametrize('change', [
    'duplicate_candidate', 'reserve_over_limit', 'unknown_stratum',
    'primary_over_slots', 'duplicate_draw_order',
])
def test_candidate_validation_is_not_bypassed(change):
    rows, records = _settled()
    if change == 'duplicate_candidate':
        rows.append(_candidate(8, role='reserve', candidate_id='k5'))
    elif change == 'reserve_over_limit':
        rows += [_candidate(n, role='reserve') for n in (8, 9)]
    elif change == 'unknown_stratum':
        rows.append(_candidate(8, dict(A, color='other'), 'reserve'))
    elif change == 'primary_over_slots':
        rows.append(_candidate(2))
    else:
        rows.append(_candidate(5, role='reserve', candidate_id='x',
                               group_id='x', block_pos=[0.5, 0, 0]))
    with pytest.raises(ValueError):
        _call(_frames(), rows, records)


def test_simultaneously_promoted_reserves_may_settle_out_of_order():
    reserves = [_candidate(n, role='reserve') for n in (5, 7, 9)]
    extra, extra_records = _full_b()
    rows = reserves + extra
    # 空き2件で繰り上げた2件のうち後ろが先に確定してもよいが、
    # 棄却が出るまで3件目は繰り上がらない。
    first = _call(_frames(), rows,
                  [_record(reserves[1])] + extra_records)[0]
    assert _ids(first['adopted']) == ['k7']
    assert _ids(first['pending_reserves']) == ['k5']
    assert _ids(first['unused_reserves']) == ['k9']
    # 先頭の棄却で3件目が繰り上がり、その確定が先でもよい。
    later = _call(_frames(), rows, [_record(reserves[0], 'rejected'),
                                    _record(reserves[2])]
                  + extra_records)[0]
    assert _ids(later['adopted']) == ['k9']
    assert _ids(later['pending_reserves']) == ['k7']
    assert (later['remaining_slots'],
            later['shortage_after_pending']) == (1, 0)
    # 先頭が未確定でも、2件目の棄却で3件目は繰り上がる。
    parallel = _call(_frames(), rows, [_record(reserves[1], 'rejected'),
                                        _record(reserves[2])]
                     + extra_records)[0]
    assert _ids(parallel['adopted']) == ['k9']
    assert _ids(parallel['pending_reserves']) == ['k5']
    assert (parallel['remaining_slots'],
            parallel['shortage_after_pending']) == (1, 0)
    with pytest.raises(ValueError):
        _call(_frames(), rows, [_record(reserves[2])] + extra_records)
