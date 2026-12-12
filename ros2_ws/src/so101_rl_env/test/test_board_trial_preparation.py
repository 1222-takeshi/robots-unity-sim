"""合成データで盤面試行の予約・指示配線を確かめる。

件数、組み合わせ、テンプレート、言語、理由コードは合成テスト用の
明示値で、正式な設定値を定めるものではない。教師は実行しない。
"""

from copy import deepcopy
import inspect
import json

import pytest

from so101_rl_env import board_trial_preparation as btp
from so101_rl_env import position_reservations as pr

A = {'color': 'red', 'radius': 'r1', 'direction': 'd1'}
B = {'color': 'red', 'radius': 'r1', 'direction': 'd2'}


def _frames():
    return [dict(A, slots=2, reserve_limit=3),
            dict(B, slots=1, reserve_limit=1)]


def _candidate(index, stratum=A, role='primary', **patch):
    row = dict(stratum, run_id='run', purpose='boards', seed=7,
               draw_order=index, role=role, candidate_id=f'k{index}',
               group_id=f'g{index}', block_pos=[index / 100, 0, 0])
    return {**row, **patch}


def _rows():
    return [_candidate(1), _candidate(0),
            _candidate(7, role='reserve'), _candidate(5, role='reserve'),
            _candidate(50, B), _candidate(51, B, 'reserve')]


def _inputs(*indexes):
    return [{'candidate_id': f'k{n}', 'reservation_id': f'res-{n}',
             'assignments': [
                 {'instruction_id': 'to-blue', 'zone_color': 'blue',
                  'template_id': 'train_p1'},
                 {'instruction_id': 'to-yellow', 'zone_color': 'yellow',
                  'template_id': 'train_p1'}]} for n in indexes]


def _config(path):
    return {'ledger_path': path, 'excluded_keys': set(),
            'expected_count': 2,
            'allowed_combinations': [('red', 'blue'), ('red', 'yellow')],
            'forbidden_combinations': [('red', 'green')],
            'allowed_template_ids': ['train_p1'],
            'forbidden_template_ids': ['eval_e1'], 'language': 'ja'}


def _audit_config():
    return {'terminal_states': ['done', 'timeout'],
            'rejection_reason_codes': ['teacher_failed'],
            'not_attempted_reason_codes': ['board_aborted']}


def _record(row, outcome='adopted', successes=None):
    adopted = outcome == 'adopted'
    successes = [adopted, adopted] if successes is None else successes
    children = [{
        'instruction_id': name, 'template_id': 'train_p1',
        'started': True, 'success': success,
        'terminal_state': 'done' if success else 'timeout',
        'released': success, 'verified': True,
        'not_attempted_reason_code': None,
        'episode_id': f"e-{row['candidate_id']}-{name}"}
        for name, success in zip(('to-blue', 'to-yellow'), successes)]
    return {'candidate_id': row['candidate_id'],
            'group_id': row['group_id'], 'retry_number': 0,
            'allowed_instruction_ids': ['to-blue', 'to-yellow'],
            'instructions': children, 'outcome': outcome,
            'rejection_reason_code': None if adopted else 'teacher_failed',
            'episode_ids': [row['episode_id'] for row in children]}


def _settled():
    rows = _rows()
    by_id = {row['candidate_id']: row for row in rows}
    return rows, [_record(by_id['k0']), _record(by_id['k1'], 'rejected'),
                  _record(by_id['k50'])]


def _seed_primaries(path, rows):
    btp.prepare_primary_board_trials(
        _frames(), rows, trial_inputs=_inputs(0, 1, 50), **_config(path))


def _pending(path, rows, records, inputs, **overrides):
    return btp.prepare_pending_board_trials(
        _frames(), rows, records, trial_inputs=inputs,
        **{**_config(path), **_audit_config(), **overrides})


def test_primary_trials_are_ordered_reserved_and_expanded(tmp_path):
    path, rows, inputs = tmp_path / 'ledger.json', _rows(), _inputs(50, 1, 0)
    before = deepcopy((rows, inputs))
    config = _config(path)
    # 反復可能オブジェクトの設定も全盤面で使い直せる。
    config['allowed_combinations'] = iter(config['allowed_combinations'])
    result = btp.prepare_primary_board_trials(
        iter(_frames()), iter(rows), trial_inputs=iter(inputs), **config)
    assert [p['candidate']['candidate_id'] for p in result] == [
        'k0', 'k1', 'k50']
    assert [p['reservation']['reservation_id'] for p in result] == [
        'res-0', 'res-1', 'res-50']
    assert [r['task_text'] for r in result[0]['instructions']] == [
        '赤色のブロックを青色の置き場に置く',
        '赤色のブロックを黄色の置き場に置く']
    ledger = json.loads(path.read_text())
    assert ledger['tasks'] == [p['reservation'] for p in result]
    # 予備は先行して予約しない。同じ入力の再開は台帳を変えない。
    assert {r['group_id'] for r in ledger['tasks']}.isdisjoint(
        {'g5', 'g7', 'g51'})
    content = path.read_bytes()
    assert btp.prepare_primary_board_trials(
        _frames(), rows, trial_inputs=inputs,
        **_config(path)) == result
    assert path.read_bytes() == content
    result[0]['candidate']['block_pos'][0] = 9
    assert result[0]['instructions'][0]['block_pos'][0] == 0
    assert (rows, inputs) == before


@pytest.mark.parametrize('change', [
    'missing', 'reserve', 'unknown', 'duplicate_candidate',
    'duplicate_reservation', 'extra_key', 'blank_id'])
def test_primary_inputs_must_match_exactly(tmp_path, change):
    inputs = _inputs(0, 1, 50)
    if change == 'missing':
        inputs.pop()
    elif change == 'reserve':
        inputs += _inputs(5)
    elif change == 'unknown':
        inputs += _inputs(90)
    elif change == 'duplicate_candidate':
        inputs.append(dict(inputs[0], reservation_id='other'))
    elif change == 'duplicate_reservation':
        inputs[1]['reservation_id'] = inputs[0]['reservation_id']
    elif change == 'extra_key':
        inputs[0]['note'] = 'x'
    else:
        inputs[0]['reservation_id'] = ' '
    path = tmp_path / 'ledger.json'
    with pytest.raises(ValueError):
        btp.prepare_primary_board_trials(
            _frames(), _rows(), trial_inputs=inputs, **_config(path))
    assert not path.exists()


@pytest.mark.parametrize('change', ['forbidden', 'excluded', 'collision'])
def test_failed_preparation_leaves_the_ledger_unchanged(tmp_path, change):
    path, inputs = tmp_path / 'ledger.json', _inputs(0, 1, 50)
    config = _config(path)
    if change == 'forbidden':
        inputs[2]['assignments'][0]['zone_color'] = 'green'
    elif change == 'excluded':
        config['excluded_keys'] = {(0.5, 0, 0)}
    else:
        pr.reserve(path, [{'reservation_id': 'other', 'purpose': 'x',
                           'group_id': 'other', 'block_pos': [0.5, 0, 0]}],
                   set())
    before = path.read_bytes() if path.exists() else None
    with pytest.raises(ValueError):
        btp.prepare_primary_board_trials(
            _frames(), _rows(), trial_inputs=inputs, **config)
    assert (path.read_bytes() if path.exists() else None) == before


def test_no_primary_or_pending_does_not_change_the_ledger(tmp_path):
    path = tmp_path / 'ledger.json'
    assert btp.prepare_primary_board_trials(
        _frames(), [_candidate(5, role='reserve')], trial_inputs=[],
        **_config(path)) == []
    assert not path.exists()
    rows, records = _settled()
    _seed_primaries(path, rows)
    _pending(path, rows, records, _inputs(5))
    by_id = {row['candidate_id']: row for row in rows}
    records.append(_record(by_id['k5']))
    before = path.read_bytes()
    assert _pending(path, rows, records, []) == []
    assert path.read_bytes() == before


def test_only_the_pending_reserve_is_prepared(tmp_path):
    path = tmp_path / 'ledger.json'
    rows, records = _settled()
    _seed_primaries(path, rows)
    result = _pending(path, iter(rows), iter(records), _inputs(5),
                      terminal_states=iter(['done', 'timeout']))
    assert [p['candidate']['candidate_id'] for p in result] == ['k5']
    assert result[0]['reservation'] == {
        'reservation_id': 'res-5', 'purpose': 'boards', 'group_id': 'g5',
        'block_pos': [0.05, 0, 0]}
    assert json.loads(path.read_text())['tasks'][-1] == (
        result[0]['reservation'])
    assert len(result[0]['instructions']) == 2
    # 待ち予備の棄却を記録すれば、次の予備だけが待ちになる。
    by_id = {row['candidate_id']: row for row in rows}
    nxt = _pending(path, rows, records + [_record(by_id['k5'], 'rejected')],
                   _inputs(7))
    assert [p['candidate']['candidate_id'] for p in nxt] == ['k7']


@pytest.mark.parametrize('change', [
    'skip_pending', 'unused', 'primary', 'settled', 'unsettled_primary',
    'partial_adoption', 'skipped_record', 'count_mismatch',
    'unknown_reason'])
def test_pending_rejects_skips_and_inconsistent_records(tmp_path, change):
    rows, records = _settled()
    by_id = {row['candidate_id']: row for row in rows}
    inputs = _inputs(5)
    path = tmp_path / 'ledger.json'
    _seed_primaries(path, rows)
    if change == 'skip_pending':
        inputs = []
    elif change == 'unused':
        inputs = _inputs(7)
    elif change == 'primary':
        inputs = _inputs(0)
    elif change == 'settled':
        _pending(path, rows, records, _inputs(5))
        records.append(_record(by_id['k5'], 'rejected'))
    elif change == 'unsettled_primary':
        records.pop()
    elif change == 'partial_adoption':
        records[0] = _record(by_id['k0'], successes=[True, False])
    elif change == 'skipped_record':
        records.append(_record(by_id['k7']))
    elif change == 'count_mismatch':
        record = records[0]
        record['allowed_instruction_ids'] = ['to-blue']
        record['instructions'] = record['instructions'][:1]
        record['episode_ids'] = record['episode_ids'][:1]
    else:
        records[1]['rejection_reason_code'] = 'other'
    before = path.read_bytes()
    with pytest.raises(ValueError):
        _pending(path, rows, records, inputs)
    assert path.read_bytes() == before


@pytest.mark.parametrize('seed', ['none', 'partial', 'wrong_group'])
def test_unreserved_settled_records_do_not_advance_the_queue(tmp_path, seed):
    path = tmp_path / 'ledger.json'
    rows, records = _settled()
    if seed != 'none':
        pr.reserve(path, [
            {'reservation_id': f'res-{n}', 'purpose': 'boards',
             'group_id': 'other' if seed == 'wrong_group' and n == 1
             else f'g{n}', 'block_pos': [n / 100, 0, 0]}
            for n in ((0, 1) if seed == 'partial' else (0, 1, 50))], set())
    before = path.read_bytes() if path.exists() else None
    with pytest.raises(ValueError):
        _pending(path, rows, records, _inputs(5))
    assert (path.read_bytes() if path.exists() else None) == before


@pytest.mark.parametrize('function', [
    btp.prepare_primary_board_trials, btp.prepare_pending_board_trials])
def test_configuration_has_no_defaults(function):
    assert all(parameter.default is inspect.Parameter.empty
               for parameter in
               inspect.signature(function).parameters.values())
