"""合成設定と保存済み偽記録で候補別の指示照合を確かめる。"""

import inspect

import pytest

from so101_rl_env.board_audit_storage import load_board_audit, save_board_audit
from so101_rl_env.reserve_promotion import promote_reserves
from so101_rl_env.verified_board_audit import load_verified_board_audit


# 件数・組み合わせ・テンプレート選択・理由コードは合成テスト用。
STRATUM = {'color': 'red', 'radius': 'r1', 'direction': 'd1'}
AUDIT = {
    'allowed_template_ids': ['train_p1', 'train_p2'],
    'terminal_states': ['done'],
    'rejection_reason_codes': ['failed'],
    'not_attempted_reason_codes': ['skipped'],
}
EXPANSION = {
    'expected_count': 2,
    'allowed_combinations': [('red', 'blue'), ('red', 'yellow')],
    'forbidden_combinations': [('red', 'green')],
    'forbidden_template_ids': ['eval_e1'],
}


def _assignment(index):
    return {
        'candidate_id': f'c{index}',
        'assignments': [
            {'instruction_id': f'i{number}', 'zone_color': color,
             'template_id': template}
            for number, (color, template) in enumerate(
                zip(('blue', 'yellow'), AUDIT['allowed_template_ids']))],
    }


def _record(index, *, rejected):
    children = [
        dict(instruction_id=row['instruction_id'],
             template_id=row['template_id'], started=True,
             success=not rejected, terminal_state='done', released=True,
             verified=True, not_attempted_reason_code=None,
             episode_id=f'e{index}-{row["instruction_id"]}')
        for row in _assignment(index)['assignments']]
    return dict(candidate_id=f'c{index}', group_id=f'g{index}', retry_number=0,
                instructions=children,
                allowed_instruction_ids=[r['instruction_id']
                                         for r in children],
                episode_ids=[r['episode_id'] for r in children],
                outcome='rejected' if rejected else 'adopted',
                rejection_reason_code='failed' if rejected else None)


@pytest.fixture
def scenario():
    frames = [dict(STRATUM, slots=2, reserve_limit=2)]
    candidates = [
        dict(STRATUM, candidate_id=f'c{i}', group_id=f'g{i}', run_id='fake',
             purpose='fake', seed=i, draw_order=i, block_pos=[i / 100, 0, 0],
             role='primary' if i < 2 else 'reserve')
        for i in range(4)]
    records = [_record(i, rejected=i == 0) for i in range(3)]
    assignments = [_assignment(i) for i in range(3)]
    return frames, candidates, records, assignments


def _load(path, frames, candidates, assignments, **overrides):
    return load_verified_board_audit(
        frames, candidates, audit_path=path, candidate_assignments=assignments,
        **{**AUDIT, **EXPANSION, **overrides})


def test_loads_settled_records_with_unused_reserve(tmp_path, scenario):
    frames, candidates, records, assignments = scenario
    path = tmp_path / 'audit.json'
    save_board_audit(path, records, **AUDIT)
    for row in assignments:
        row['assignments'] = iter(row['assignments'])
    assert _load(
        path, iter(frames), iter(candidates), iter(assignments),
        allowed_template_ids=iter(AUDIT['allowed_template_ids']),
        allowed_combinations=iter(EXPANSION['allowed_combinations']),
        terminal_states=iter(AUDIT['terminal_states'])) == records


@pytest.mark.parametrize('change, message', [
    ('rename', '許可指示ID'), ('allowed_order', '許可指示ID'),
    ('template', 'テンプレート'), ('child_order', '指示別記録の順序'),
])
def test_rejects_saveable_tampering(tmp_path, scenario, change, message):
    frames, candidates, records, assignments = scenario
    record = records[0]
    children = record['instructions']
    if change == 'rename':
        children[0]['instruction_id'] = 'renamed'
        record['allowed_instruction_ids'][0] = 'renamed'
    elif change == 'allowed_order':
        record['allowed_instruction_ids'].reverse()
    elif change == 'template':
        children[0]['template_id'] = children[1]['template_id']
    else:
        children.reverse()
        record['episode_ids'].reverse()
    path = tmp_path / 'audit.json'
    save_board_audit(path, records, **AUDIT)
    loaded = load_board_audit(path, **AUDIT)
    assert loaded == records
    promote_reserves(frames, candidates, loaded, **AUDIT)
    with pytest.raises(ValueError, match=message):
        _load(path, frames, candidates, assignments)


@pytest.mark.parametrize('change, message', [
    ('missing', '過不足'), ('extra', '過不足'), ('duplicate', '重複'),
    ('bad_id', 'candidate_id'), ('bad_keys', 'キー'), ('forbidden', '禁止'),
])
def test_rejects_invalid_assignments(tmp_path, scenario, change, message):
    frames, candidates, records, assignments = scenario
    if change == 'missing':
        assignments.pop()
    elif change == 'extra':
        assignments.append(_assignment(3))
    elif change == 'duplicate':
        assignments.append(_assignment(0))
    elif change == 'bad_id':
        assignments[0]['candidate_id'] = []
    elif change == 'bad_keys':
        assignments[0]['extra'] = True
    else:
        assignments[0]['assignments'][0]['zone_color'] = 'green'
    path = tmp_path / 'audit.json'
    save_board_audit(path, records, **AUDIT)
    with pytest.raises(ValueError, match=message):
        _load(path, frames, candidates, assignments)


@pytest.mark.parametrize('change, message', [
    ('unused', '繰り上げ'), ('unsettled', '採否未確定'),
    ('group', '盤面ID'),
])
def test_rejects_invalid_candidate_outcomes(tmp_path, scenario, change,
                                            message):
    frames, candidates, records, assignments = scenario
    if change == 'unused':
        records.append(_record(3, rejected=False))
        assignments.append(_assignment(3))
    elif change == 'unsettled':
        del records[1]
        del assignments[1]
    else:
        records[0]['group_id'] = 'other'
    path = tmp_path / 'audit.json'
    save_board_audit(path, records, **AUDIT)
    with pytest.raises(ValueError, match=message):
        _load(path, frames, candidates, assignments)


def test_pending_reserve_needs_no_assignment(tmp_path, scenario):
    frames, candidates, records, assignments = scenario
    records.pop()
    assignments.pop()
    path = tmp_path / 'audit.json'
    save_board_audit(path, records, **AUDIT)
    assert _load(path, frames, candidates, assignments) == records


def test_empty_records_for_zero_slots(tmp_path):
    path = tmp_path / 'audit.json'
    save_board_audit(path, [], **AUDIT)
    frames = [dict(STRATUM, slots=0, reserve_limit=0)]
    assert _load(path, frames, [], []) == []


@pytest.mark.parametrize('key, value, message', [
    ('expected_count', 0, 'expected_count'),
    ('expected_count', True, 'expected_count'),
    ('allowed_combinations', [('red',)], 'allowed_combinations'),
    ('forbidden_combinations', [('red', 'unknown')], 'forbidden_combinations'),
    ('forbidden_combinations', [('red', 'green')] * 2, '重複'),
    ('forbidden_combinations', [('red', 'blue')], '組み合わせが重な'),
    ('allowed_template_ids', [], 'allowed_template_ids'),
    ('forbidden_template_ids', ['unknown'], 'forbidden_template_ids'),
    ('forbidden_template_ids', ['train_p1'], 'テンプレートが重な'),
])
def test_empty_records_reject_invalid_config(tmp_path, key, value, message):
    path = tmp_path / 'audit.json'
    save_board_audit(path, [], **AUDIT)
    frames = [dict(STRATUM, slots=0, reserve_limit=0)]
    with pytest.raises(ValueError, match=message):
        _load(path, frames, [], [], **{key: value})


def test_no_defaults():
    signature = inspect.signature(load_verified_board_audit)
    assert all(p.default is p.empty for p in signature.parameters.values())
