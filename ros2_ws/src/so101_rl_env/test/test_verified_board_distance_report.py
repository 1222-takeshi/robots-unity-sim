"""合成監査と位置予約から盤面集合の距離観測への接続を確かめる。"""

import inspect

import pytest

from so101_rl_env.board_audit_storage import save_board_audit
from so101_rl_env.position_reservations import reserve
from so101_rl_env.verified_board_distance_report import (
    report_verified_board_distances,
)

AUDIT = dict(allowed_template_ids=['train_p1'], terminal_states=['done'],
             rejection_reason_codes=['failed'],
             not_attempted_reason_codes=['skipped'])
STRATUM = dict(color='red', radius='fake-r', direction='fake-d')


@pytest.fixture
def scenario(tmp_path):
    candidates, records, trials, rows, centers = [], [], [], [], []
    for i in range(3):
        cid, gid, rid = f'c{i}', f'g{i}', f'r{i}'
        position = [i / 100, 0, 0]
        candidates.append(dict(
            STRATUM, run_id='fake-run', purpose='fake', seed=i, draw_order=i,
            role='primary', candidate_id=cid, group_id=gid,
            block_pos=position))
        assignment = dict(instruction_id=f'i{i}', template_id='train_p1')
        child = dict(assignment, started=True, success=i != 0, released=True,
                     verified=True, terminal_state='done', episode_id=f'e{i}',
                     not_attempted_reason_code=None)
        records.append(dict(
            candidate_id=cid, group_id=gid, retry_number=0,
            instructions=[child], allowed_instruction_ids=[f'i{i}'],
            episode_ids=[child['episode_id']],
            outcome='adopted' if i else 'rejected',
            rejection_reason_code=None if i else 'failed'))
        trials.append(dict(candidate_id=cid, reservation_id=rid,
                           assignments=[dict(assignment, zone_color='blue')]))
        rows.append(dict(reservation_id=rid, purpose='fake', group_id=gid,
                         block_pos=position.copy()))
        centers.append(dict(candidate_id=cid,
                            zone_centers={'blue': [0, i + 1, 0]}))
    # 監査記録を持たない予備候補。予約はあっても結果には含めない。
    candidates.append(dict(
        candidates[0], seed=3, draw_order=3, role='reserve',
        candidate_id='c3', group_id='g3', block_pos=[0.03, 0, 0]))
    rows.append(dict(reservation_id='r3', purpose='fake', group_id='g3',
                     block_pos=[0.03, 0, 0]))
    audit_path = tmp_path / 'audit.json'
    ledger_path = tmp_path / 'ledger.json'
    save_board_audit(audit_path, records[1:] + records[:1], **AUDIT)
    reserve(ledger_path, rows, set())
    return dict(
        frames=[dict(STRATUM, slots=3, reserve_limit=1)],
        candidates=candidates,
        audit_path=audit_path, ledger_path=ledger_path,
        recorded_trials=trials[::-1],
        candidate_zone_centers=[centers[0], centers[2], centers[1]],
        expected_count=1, allowed_combinations=[('red', 'blue')],
        forbidden_combinations=[], forbidden_template_ids=[],
        axes=[1], metric='euclidean', **AUDIT)


def test_observes_in_audit_order_with_iterators(scenario):
    for trial in scenario['recorded_trials']:
        trial['assignments'] = iter(trial['assignments'])
    for key in ('frames', 'candidates', 'recorded_trials', 'axes',
                'candidate_zone_centers',
                'allowed_combinations', 'forbidden_combinations',
                'allowed_template_ids', 'forbidden_template_ids'):
        scenario[key] = iter(scenario[key])
    result = report_verified_board_distances(**scenario)
    assert result['schema_version'] == 1
    assert [v['record']['candidate_id'] for v in result['verified']] == [
        'c1', 'c2', 'c0']
    assert [v['record']['outcome'] for v in result['verified']] == [
        'adopted', 'adopted', 'rejected']
    boards = result['distances']['boards']
    assert [b['group_id'] for b in boards] == ['g1', 'g2', 'g0']
    assert [b['rows'][0]['instruction_id'] for b in boards] == [
        'i1', 'i2', 'i0']
    assert [b['rows'][0]['zone_center'][1] for b in boards] == [2, 3, 1]
    assert [b['rows'][0]['distance_m'] for b in boards] == [2, 3, 1]


def test_keeps_assignments_while_reading_centers(scenario):
    trials = scenario['recorded_trials']
    centers = scenario['candidate_zone_centers']

    def tampering_centers():
        for trial in trials:
            trial['assignments'][0]['instruction_id'] = 'unverified'
        yield from centers

    scenario['candidate_zone_centers'] = tampering_centers()
    boards = report_verified_board_distances(**scenario)['distances']['boards']
    assert [b['rows'][0]['instruction_id'] for b in boards] == [
        'i1', 'i2', 'i0']


@pytest.mark.parametrize('change, message', [
    ('valid', None), ('extra', '過不足'), ('axes', 'axes'), ('metric', 'metric'),
])
def test_empty_records(scenario, change, message):
    scenario['audit_path'].unlink()
    save_board_audit(scenario['audit_path'], [], **AUDIT)
    centers = scenario['candidate_zone_centers']
    scenario.update(
        frames=[dict(STRATUM, slots=0, reserve_limit=0)], candidates=[],
        ledger_path=42, recorded_trials=[], candidate_zone_centers=[])
    if change == 'extra':
        scenario['candidate_zone_centers'] = centers[:1]
    elif change in ('axes', 'metric'):
        scenario[change] = {'axes': iter([1, 1]), 'metric': 1}[change]
    if message is None:
        assert report_verified_board_distances(**scenario) == {
            'schema_version': 1, 'verified': [], 'distances': None}
    else:
        with pytest.raises(ValueError, match=message):
            report_verified_board_distances(**scenario)


@pytest.mark.parametrize('change, message', [
    ('missing', '過不足'), ('extra', '過不足'), ('duplicate', '重複'),
    ('unrecorded', '過不足'),
    ('extra_key', '申告キー'), ('missing_key', '申告キー'),
    ('blank', 'candidate_id'), ('number', 'candidate_id'),
    ('reservation', '予約ID.*ありません'), ('zone_color', '置き場色'),
])
def test_rejects_invalid_input(scenario, change, message):
    centers = scenario['candidate_zone_centers']
    if change == 'missing':
        centers.pop()
    elif change == 'extra':
        centers.append(dict(centers[0], candidate_id='unknown'))
    elif change == 'unrecorded':
        centers.append(dict(centers[0], candidate_id='c3'))
    elif change == 'duplicate':
        centers.append(centers[0].copy())
    elif change == 'extra_key':
        centers[0]['extra'] = True
    elif change == 'missing_key':
        del centers[0]['zone_centers']
    elif change in ('blank', 'number'):
        centers[0]['candidate_id'] = ' ' if change == 'blank' else 42
    elif change == 'reservation':
        scenario['recorded_trials'][0]['reservation_id'] = 'absent'
    elif change == 'zone_color':
        centers[0]['zone_centers'] = {'red': [0, 1, 0]}
    with pytest.raises(ValueError, match=message):
        report_verified_board_distances(**scenario)


def test_no_defaults():
    signature = inspect.signature(report_verified_board_distances)
    assert all(p.default is p.empty for p in signature.parameters.values())
