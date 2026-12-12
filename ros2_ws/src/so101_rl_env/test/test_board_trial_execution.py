"""合成の教師関数で盤面試行の実行・監査記録・繰り上げを確かめる。

件数、組み合わせ、テンプレート、言語、理由コードとその対応付けは
合成テスト用の明示値で、正式な設定値を定めるものではない。
実教師・描画・推論は実行しない。
"""

import inspect
import json

import pytest

from so101_rl_env import board_audit_storage as bas
from so101_rl_env import board_trial_execution as bte
from so101_rl_env import position_reservations as pr

A = {'color': 'red', 'radius': 'r1', 'direction': 'd1'}
B = {'color': 'red', 'radius': 'r1', 'direction': 'd2'}
REASONS = {cause: f'why-{cause}' for cause in bte.CAUSES}


def _candidate(index, stratum=A, role='primary'):
    return dict(stratum, run_id='run', purpose='boards', seed=7,
                draw_order=index, role=role, candidate_id=f'k{index}',
                group_id=f'g{index}', block_pos=[index / 100, 0, 0])


def _rows():
    return [_candidate(1), _candidate(0), _candidate(9, role='reserve'),
            _candidate(5, role='reserve'), _candidate(7, role='reserve'),
            _candidate(50, B), _candidate(51, B, 'reserve')]


def _frames():
    return [dict(A, slots=2, reserve_limit=3),
            dict(B, slots=1, reserve_limit=1)]


def _inputs(rows):
    return [{'candidate_id': row['candidate_id'],
             'reservation_id': f"res-{row['candidate_id']}",
             'assignments': [
                 {'instruction_id': 'to-blue', 'zone_color': 'blue',
                  'template_id': 'train_p1'},
                 {'instruction_id': 'to-yellow', 'zone_color': 'yellow',
                  'template_id': 'train_p1'}]} for row in rows]


def _config(tmp_path, **overrides):
    return {**{
        'ledger_path': tmp_path / 'ledger.json',
        'audit_path': tmp_path / 'audit.json', 'excluded_keys': set(),
        'expected_count': 2,
        'allowed_combinations': [('red', 'blue'), ('red', 'yellow')],
        'forbidden_combinations': [('red', 'green')],
        'allowed_template_ids': ['train_p1'],
        'forbidden_template_ids': ['eval_e1'], 'language': 'ja',
        'terminal_states': ['done', 'timeout'],
        'rejection_reason_codes': list(REASONS.values()),
        'not_attempted_reason_codes': ['board_aborted'],
        'rejection_reason_by_cause': dict(REASONS),
        'rejection_cause_priority': list(bte.CAUSES),
        'stop_on_first_incomplete': False,
        'not_attempted_reason_code': 'board_aborted',
        'retry_number': 0}, **overrides}


def _teacher(calls, failures=(), patch=None):
    def run(candidate, instruction):
        calls.append((candidate['candidate_id'],
                      instruction['instruction_id']))
        # 計画の書き換えが記録へ漏れないことも確かめる。
        candidate['group_id'] = instruction['instruction_id'] = 'mutated'
        failed = calls[-1] in failures
        return {**{'success': not failed,
                   'terminal_state': 'timeout' if failed else 'done',
                   'released': not failed, 'verified': True,
                   'episode_id': f"e-{calls[-1][0]}-{calls[-1][1]}"},
                **(patch or {})}
    return run


def _execute(tmp_path, teacher, rows=None, frames=None, inputs=None,
             **overrides):
    rows = _rows() if rows is None else rows
    return bte.execute_board_trials(
        _frames() if frames is None else frames, rows, teacher=teacher,
        trial_inputs=_inputs(rows) if inputs is None else inputs,
        **_config(tmp_path, **overrides))


def test_promotion_loop_runs_only_pending_and_saves_audit(tmp_path):
    calls = []
    result = _execute(tmp_path, _teacher(calls, failures={
        ('k1', 'to-blue'), ('k5', 'to-yellow')}))
    records = result['records']
    assert [(r['candidate_id'], r['outcome']) for r in records] == [
        ('k0', 'adopted'), ('k1', 'rejected'), ('k50', 'adopted'),
        ('k5', 'rejected'), ('k7', 'adopted')]
    # 部分成功は採用せず、原因の優先順（未実施の次に不成功）で記録する。
    assert records[1]['rejection_reason_code'] == 'why-unsuccessful'
    assert [r['success'] for r in records[1]['instructions']] == [
        False, True]
    assert records[0]['group_id'] == 'g0'
    assert records[0]['episode_ids'] == ['e-k0-to-blue', 'e-k0-to-yellow']
    # 枠が埋まった後の予備と他層の予備は試行も予約もしない。
    assert {name for name, _ in calls}.isdisjoint({'k9', 'k51'})
    ledger = json.loads((tmp_path / 'ledger.json').read_text())
    assert [r['group_id'] for r in ledger['tasks']] == [
        'g0', 'g1', 'g50', 'g5', 'g7']
    assert [s['remaining_slots'] for s in result['strata']] == [0, 0]
    assert [r['candidate_id'] for r in
            result['strata'][0]['unused_reserves']] == ['k9']
    config = _config(tmp_path)
    assert bas.load_board_audit(
        tmp_path / 'audit.json',
        **{key: config[key] for key in (
            'allowed_template_ids', 'terminal_states',
            'rejection_reason_codes', 'not_attempted_reason_codes')}
    ) == records


def test_shortage_is_left_when_reserves_run_out(tmp_path):
    calls = []
    rows = [_candidate(0), _candidate(5, role='reserve')]
    result = _execute(
        tmp_path, _teacher(calls, failures={('k0', 'to-blue'),
                                            ('k5', 'to-blue')}),
        rows=rows, frames=[dict(A, slots=2, reserve_limit=1)])
    assert [r['outcome'] for r in result['records']] == ['rejected'] * 2
    assert result['strata'][0]['remaining_slots'] == 2
    assert result['strata'][0]['shortage_after_pending'] == 2


@pytest.mark.parametrize('patch,cause', [
    ({'released': False}, 'not_released'),
    ({'verified': False}, 'not_verified'),
    ({'episode_id': None}, 'missing_episode_id'),
])
def test_each_cause_uses_the_explicit_mapping(tmp_path, patch, cause):
    rows = [_candidate(0)]
    result = _execute(tmp_path, _teacher([], patch=patch), rows=rows,
                      frames=[dict(A, slots=1, reserve_limit=0)],
                      retry_number=2)
    assert result['records'][0]['outcome'] == 'rejected'
    assert result['records'][0]['rejection_reason_code'] == f'why-{cause}'
    assert result['records'][0]['retry_number'] == 2


def test_stop_on_first_incomplete_and_priority_are_explicit(tmp_path):
    calls = []
    rows = [_candidate(0)]
    priority = ['unsuccessful'] + [c for c in bte.CAUSES
                                   if c != 'unsuccessful']
    result = _execute(
        tmp_path, _teacher(calls, failures={('k0', 'to-blue')}), rows=rows,
        frames=[dict(A, slots=1, reserve_limit=0)],
        stop_on_first_incomplete=True, rejection_cause_priority=priority)
    assert calls == [('k0', 'to-blue')]
    child = result['records'][0]['instructions'][1]
    assert child['started'] is False
    assert child['not_attempted_reason_code'] == 'board_aborted'
    assert child['success'] is child['episode_id'] is None
    # 既定の優先順ではなく、渡した優先順で理由が決まる。
    assert result['records'][0]['rejection_reason_code'] == 'why-unsuccessful'


@pytest.mark.parametrize('overrides', [
    {'rejection_reason_by_cause': {k: v for k, v in REASONS.items()
                                   if k != 'not_verified'}},
    {'rejection_reason_by_cause': {**REASONS, 'other': 'why-other'}},
    {'rejection_reason_by_cause': {**REASONS, 'unsuccessful': 'unknown'}},
    {'rejection_reason_by_cause': list(REASONS)},
    {'rejection_cause_priority': list(bte.CAUSES)[:-1]},
    {'rejection_cause_priority': ['unsuccessful'] * len(bte.CAUSES)},
    {'rejection_cause_priority': [*bte.CAUSES[:-1], 'other']},
    {'stop_on_first_incomplete': 1},
    {'not_attempted_reason_code': 'unknown'},
    {'retry_number': -1},
    {'retry_number': True},
    {'terminal_states': ['done', 'done']},
])
def test_unmapped_or_invalid_config_is_refused_before_reserving(
        tmp_path, overrides):
    calls = []
    with pytest.raises(ValueError):
        _execute(tmp_path, _teacher(calls), **overrides)
    assert calls == []
    assert not (tmp_path / 'ledger.json').exists()
    assert not (tmp_path / 'audit.json').exists()


def test_existing_audit_and_bad_inputs_are_refused_before_running(tmp_path):
    calls = []
    (tmp_path / 'audit.json').write_text('{}')
    with pytest.raises(ValueError):
        _execute(tmp_path, _teacher(calls))
    (tmp_path / 'audit.json').unlink()
    rows, inputs = _rows(), _inputs(_rows())
    with pytest.raises(ValueError):  # 予備の入力欠落も事前に拒否する。
        _execute(tmp_path, _teacher(calls), rows=rows, inputs=inputs[:-1])
    inputs[-1]['assignments'][0]['zone_color'] = 'green'
    with pytest.raises(ValueError):  # 未使用になり得る予備の指示も検証。
        _execute(tmp_path, _teacher(calls), rows=rows, inputs=inputs)
    with pytest.raises(ValueError):
        _execute(tmp_path, None)
    assert calls == []
    assert not (tmp_path / 'ledger.json').exists()


@pytest.mark.parametrize('result', [
    {'success': True},
    {'success': 1, 'terminal_state': 'done', 'released': True,
     'verified': True, 'episode_id': 'e'},
    {'success': True, 'terminal_state': 'unknown', 'released': True,
     'verified': True, 'episode_id': 'e'},
    {'success': True, 'terminal_state': 'done', 'released': True,
     'verified': True, 'episode_id': ' '},
    {'success': True, 'terminal_state': 'done', 'released': True,
     'verified': True, 'episode_id': 'same'},
    'done',
])
def test_invalid_teacher_result_saves_no_audit(tmp_path, result):
    # 最後の辞書は全指示で同じエピソードIDになる重複ケース。
    with pytest.raises(ValueError):
        _execute(tmp_path, lambda candidate, instruction: result)
    assert not (tmp_path / 'audit.json').exists()


def test_teacher_exception_propagates_without_audit(tmp_path):
    def broken(candidate, instruction):
        raise RuntimeError('synthetic')
    with pytest.raises(RuntimeError):
        _execute(tmp_path, broken)
    assert not (tmp_path / 'audit.json').exists()
    assert (tmp_path / 'ledger.json').exists()  # 予約は戻さない。


def test_no_setting_has_a_default():
    parameters = inspect.signature(bte.execute_board_trials).parameters
    assert all(p.default is inspect.Parameter.empty
               for p in parameters.values())


def test_path_collision_and_reserve_reservation_ids_are_prechecked(
        tmp_path):
    calls = []
    with pytest.raises(ValueError):
        _execute(tmp_path, _teacher(calls),
                 audit_path=tmp_path / 'ledger.json')
    with pytest.raises(ValueError):
        _execute(tmp_path, _teacher(calls),
                 audit_path=tmp_path / 'ledger.json.lock')
    rows, inputs = _rows(), _inputs(_rows())
    inputs[-1]['reservation_id'] = ' '
    with pytest.raises(ValueError):  # 未使用予備の予約IDも事前に検証。
        _execute(tmp_path, _teacher(calls), rows=rows, inputs=inputs)
    inputs[-1]['reservation_id'] = inputs[0]['reservation_id']
    with pytest.raises(ValueError):
        _execute(tmp_path, _teacher(calls), rows=rows, inputs=inputs)
    assert calls == []
    assert not (tmp_path / 'ledger.json').exists()


def _reservation(index, **override):
    row = _candidate(index)
    return {'reservation_id': f'res-k{index}',
            **{key: row[key]
               for key in ('purpose', 'group_id', 'block_pos')},
            **override}


@pytest.mark.parametrize('index', [5, 51])  # 繰り上がる予備と未使用の予備。
def test_excluded_reserve_is_refused_before_running(tmp_path, index):
    calls = []
    with pytest.raises(ValueError, match='除外対象'):
        _execute(tmp_path, _teacher(calls, failures={('k1', 'to-blue')}),
                 excluded_keys={tuple(_candidate(index)['block_pos'])})
    assert calls == []
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('existing,message', [
    (_reservation(5, reservation_id='other', group_id='other'), '予約済み'),
    (_reservation(5, block_pos=[0.9, 0, 0]), '内容が異なります'),
])
def test_reserve_conflicting_with_ledger_is_refused_before_running(
        tmp_path, existing, message):
    calls = []
    ledger = tmp_path / 'ledger.json'
    pr.reserve(ledger, [existing], set())
    before = ledger.read_bytes()
    with pytest.raises(ValueError, match=message):
        # k1 が落ちれば k5 が繰り上がる。衝突は実行前に分かること。
        _execute(tmp_path, _teacher(calls, failures={('k1', 'to-blue')}))
    assert calls == []
    assert ledger.read_bytes() == before
    assert not (tmp_path / 'audit.json').exists()


def test_identical_reservation_of_reserve_skips_exclusion(tmp_path):
    existing = _reservation(5)
    pr.reserve(tmp_path / 'ledger.json', [existing], set())
    result = _execute(
        tmp_path, _teacher([], failures={('k1', 'to-blue')}),
        excluded_keys={tuple(existing['block_pos'])})
    assert result['records'][-1]['candidate_id'] == 'k5'
    assert (tmp_path / 'audit.json').exists()


def test_no_candidates_does_not_touch_the_ledger(tmp_path):
    result = _execute(tmp_path, _teacher([]), rows=[],
                      frames=[dict(A, slots=1, reserve_limit=0)])
    assert result['records'] == []
    assert not (tmp_path / 'ledger.json').exists()


def test_iterators_and_caller_mutation_do_not_change_the_run(tmp_path):
    calls, rows = [], [_candidate(0)]
    inputs = _inputs(rows)
    inputs[0]['assignments'] = iter(inputs[0]['assignments'])
    reasons = dict(REASONS)
    inner = _teacher(calls, failures={('k0', 'to-blue')})

    def mutating(candidate, instruction):
        reasons['unsuccessful'] = 'why-not_verified'
        return inner(candidate, instruction)
    result = _execute(
        tmp_path, mutating, rows=rows, inputs=iter(inputs),
        frames=[dict(A, slots=1, reserve_limit=0)],
        rejection_reason_by_cause=reasons,
        allowed_combinations=iter([('red', 'blue'), ('red', 'yellow')]))
    assert result['records'][0]['rejection_reason_code'] == (
        'why-unsuccessful')


def test_duplicate_episode_stops_before_the_next_board(tmp_path):
    calls = []

    def same(candidate, instruction):
        calls.append(candidate['candidate_id'])
        return {'success': True, 'terminal_state': 'done',
                'released': True, 'verified': True, 'episode_id': 'same'}
    with pytest.raises(ValueError):
        _execute(tmp_path, same)
    assert calls == ['k0', 'k0']
    assert not (tmp_path / 'audit.json').exists()
