"""合成監査と位置予約台帳の読み戻し照合を確かめる。"""

import inspect

import pytest

from so101_rl_env.board_audit_storage import save_board_audit
from so101_rl_env.position_reservations import reserve
from so101_rl_env.verified_board_reservations import (
    load_verified_board_reservations,
)

AUDIT = dict(allowed_template_ids=['train_p1'], terminal_states=['done'],
             rejection_reason_codes=['failed'],
             not_attempted_reason_codes=['skipped'])
EXPANSION = dict(expected_count=1, allowed_combinations=[('red', 'blue')],
                 forbidden_combinations=[], forbidden_template_ids=[])
STRATUM = dict(color='red', radius='fake-r', direction='fake-d')


@pytest.fixture
def scenario(tmp_path):
    frames = [dict(STRATUM, slots=2, reserve_limit=1)]
    candidates, records, trials, rows = [], [], [], []
    for i in range(3):
        candidate_id, group_id, rid = f'c{i}', f'g{i}', f'r{i}'
        position = [i / 100, 0, 0]
        candidates.append(dict(
            STRATUM, run_id='fake-run', purpose='fake', seed=i, draw_order=i,
            role='reserve' if i == 2 else 'primary', candidate_id=candidate_id,
            group_id=group_id, block_pos=position))
        assignment = dict(instruction_id='i', template_id='train_p1')
        child = dict(assignment, started=True, success=i != 0, released=True,
                     verified=True, terminal_state='done', episode_id=f'e{i}',
                     not_attempted_reason_code=None)
        records.append(dict(
            candidate_id=candidate_id, group_id=group_id, retry_number=0,
            instructions=[child], allowed_instruction_ids=['i'],
            episode_ids=[child['episode_id']],
            outcome='adopted' if i else 'rejected',
            rejection_reason_code=None if i else 'failed'))
        trials.append(dict(candidate_id=candidate_id, reservation_id=rid,
                           assignments=[dict(assignment, zone_color='blue')]))
        rows.append(dict(reservation_id=rid, purpose='fake', group_id=group_id,
                         block_pos=position.copy()))
    rows.extend([
        dict(rows[0], reservation_id='other', purpose='other',
             block_pos=[0.1, 0, 0]),
        dict(rows[0], reservation_id='wrong-pos', block_pos=[0, 2e-9, 0]),
    ])
    paths = dict(audit_path=tmp_path / 'audit.json',
                 ledger_path=tmp_path / 'ledger.json')
    return frames, candidates, records, trials, rows, paths


@pytest.mark.parametrize('offset', [0, 1e-10], ids=['exact', 'rounded'])
def test_matches_in_audit_order(scenario, offset):
    frames, candidates, records, trials, rows, paths = scenario
    records = [records[1], records[0], records[2]]
    rows[0]['block_pos'][0] += offset
    save_board_audit(paths['audit_path'], records, **AUDIT)
    reserve(paths['ledger_path'], reversed(rows), set())
    for trial in trials:
        trial['assignments'] = iter(trial['assignments'])
    assert load_verified_board_reservations(
        iter(frames), iter(candidates), recorded_trials=iter(trials),
        **paths, **AUDIT, **EXPANSION) == [
            {'record': record, 'reservation': row}
            for record, row in zip(records, [rows[1], rows[0], rows[2]])]


@pytest.mark.parametrize('change, message', [
    ('unknown', '予約ID.*ありません'), ('swap', 'group_id'),
    ('purpose', 'purpose'), ('position', '位置が候補'),
    ('duplicate_rid', '予約ID.*重複'), ('duplicate_cid', '候補ID.*重複'),
    ('extra_key', 'キー'), ('missing_key', 'キー'), ('bad_trial', 'キー'),
    ('bad_rid', 'reservation_id'), ('directory', '台帳を読めません'),
    ('blank_rid', 'reservation_id'), ('blank_cid', 'candidate_id'),
    ('missing', '過不足'), ('extra', '過不足'),
    ('no_ledger', '台帳がありません'), ('bad_path', '台帳を読めません'),
    ('bad_json', 'JSON.*重複'), ('audit', '許可指示ID'),
])
def test_rejects_invalid_input(scenario, change, message):
    frames, candidates, records, trials, rows, paths = scenario
    ledger = paths['ledger_path']
    if change not in ('no_ledger', 'bad_json'):
        reserve(ledger, rows, set())
    if change == 'swap':
        trials[0]['reservation_id'], trials[1]['reservation_id'] = 'r1', 'r0'
    elif change in ('unknown', 'purpose', 'position', 'duplicate_rid',
                    'blank_rid', 'bad_rid'):
        trials[0]['reservation_id'] = {
            'unknown': 'absent', 'purpose': 'other', 'position': 'wrong-pos',
            'duplicate_rid': 'r1', 'blank_rid': ' ', 'bad_rid': [],
        }[change]
    elif change in ('duplicate_cid', 'blank_cid'):
        trials[0]['candidate_id'] = 'c1' if change == 'duplicate_cid' else ' '
    elif change == 'extra_key':
        trials[0]['extra'] = True
    elif change == 'missing_key':
        del trials[0]['assignments']
    elif change == 'missing':
        trials.pop()
    elif change == 'extra':
        trials.append(dict(trials[0], candidate_id='c3', reservation_id='r3'))
    elif change == 'bad_trial':
        trials[0] = 1
    elif change in ('bad_path', 'directory'):
        paths['ledger_path'] = 42 if change == 'bad_path' else ledger.parent
    elif change == 'bad_json':
        ledger.write_text('{"schema_version":1,"tasks":[],"tasks":[]}')
    elif change == 'audit':
        records[0]['allowed_instruction_ids'] = ['changed']
        records[0]['instructions'][0]['instruction_id'] = 'changed'
    save_board_audit(paths['audit_path'], records, **AUDIT)
    with pytest.raises(ValueError, match=message):
        load_verified_board_reservations(
            frames, candidates, recorded_trials=trials,
            **paths, **AUDIT, **EXPANSION)


def test_empty_records_without_ledger(tmp_path):
    path = tmp_path / 'audit.json'
    save_board_audit(path, [], **AUDIT)
    assert load_verified_board_reservations(
        [dict(STRATUM, slots=0, reserve_limit=0)], [], audit_path=path,
        ledger_path=42, recorded_trials=[],
        **AUDIT, **EXPANSION) == []


def test_no_defaults():
    signature = inspect.signature(load_verified_board_reservations)
    assert all(p.default is p.empty for p in signature.parameters.values())
