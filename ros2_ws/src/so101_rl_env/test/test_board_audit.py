"""合成設定で盤面監査・棄却記録の検証条件を確かめる。"""

from copy import deepcopy
import math

import pytest

from so101_rl_env import board_audit as ba


def _child(instruction='to-blue', episode='e1', **patch):
    row = {
        'instruction_id': instruction, 'template_id': 'train_p1',
        'started': True, 'success': True, 'terminal_state': 'done',
        'released': True, 'verified': True,
        'not_attempted_reason_code': None, 'episode_id': episode,
    }
    return {**row, **patch}


def _not_attempted(instruction='to-red', **patch):
    row = _child(
        instruction, None, started=False, success=None,
        terminal_state=None, released=None, verified=None,
        not_attempted_reason_code='board_aborted')
    return {**row, **patch}


def _record(children=None, **patch):
    children = [_child(), _child('to-red', 'e2')] \
        if children is None else children
    row = {
        'candidate_id': 'c1', 'group_id': 'g1', 'retry_number': 0,
        'allowed_instruction_ids': [r['instruction_id'] for r in children],
        'instructions': children, 'outcome': 'adopted',
        'rejection_reason_code': None,
        'episode_ids': [r['episode_id'] for r in children
                        if r['episode_id'] is not None],
    }
    return {**row, **patch}


def _rejected(children=None, **patch):
    children = [_child(success=False, terminal_state='timeout',
                       released=False), _not_attempted()] \
        if children is None else children
    row = _record(children, outcome='rejected',
                  rejection_reason_code='teacher_failed')
    return {**row, **patch}


def _config():
    return {
        'allowed_template_ids': ['base', 'train_p1'],
        'terminal_states': ['done', 'timeout'],
        'rejection_reason_codes': ['teacher_failed', 'quota_full'],
        'not_attempted_reason_codes': ['board_aborted'],
    }


def _call(records, **overrides):
    return ba.validate_board_audit(records, **{**_config(), **overrides})


def test_adopted_and_rejected_records_are_copied_in_order():
    records = [_record(retry_number=2),
               _rejected(candidate_id='c2', group_id='g2')]
    records[1]['instructions'][0]['episode_id'] = 'e3'
    records[1]['episode_ids'] = ['e3']
    before = deepcopy(records)
    result = _call(iter(records))
    assert result == before
    result[0]['instructions'][0]['success'] = False
    result[0]['episode_ids'].clear()
    assert records == before


def test_counts_and_codes_come_from_configuration():
    # 指示1件でもよく、全成功でも設定内の理由があれば棄却にできる。
    record = _record([_child('only', 'x')], outcome='rejected',
                     rejection_reason_code='custom')
    result = _call([record], rejection_reason_codes=['custom'],
                   terminal_states=['done'], allowed_template_ids=['train_p1'],
                   not_attempted_reason_codes=[])
    assert result[0]['outcome'] == 'rejected'
    assert _call([]) == []


@pytest.mark.parametrize('missing', list(_config()))
def test_configuration_has_no_defaults(missing):
    config = {k: v for k, v in _config().items() if k != missing}
    with pytest.raises(TypeError):
        ba.validate_board_audit([], **config)


def test_failed_attempt_without_episode_is_recorded():
    record = _rejected([
        _child(success=False, terminal_state='timeout', released=False,
               episode_id=None), _not_attempted()])
    assert _call([record])[0]['episode_ids'] == []


def test_empty_board_is_rejected():
    with pytest.raises(ValueError, match='1件以上'):
        _call([_record([], allowed_instruction_ids=[])])


@pytest.mark.parametrize('overrides', [
    {'allowed_template_ids': ['unknown_template']},
    {'allowed_template_ids': ['base', 'base']},
    {'terminal_states': {'done', 'timeout'}},
    {'rejection_reason_codes': ['teacher_failed', 'teacher_failed']},
    {'not_attempted_reason_codes': ['']},
    {'terminal_states': 'done'},
])
def test_invalid_configuration_is_rejected(overrides):
    with pytest.raises(ValueError):
        _call([_record()], **overrides)


@pytest.mark.parametrize('patch', [
    {'outcome': 'pending'}, {'outcome': 1},
    {'rejection_reason_code': 'teacher_failed'},
    {'retry_number': -1}, {'retry_number': True},
    {'retry_number': 1.0}, {'retry_number': math.nan},
    {'retry_number': math.inf}, {'candidate_id': ' '},
    {'allowed_instruction_ids': ['to-blue', 'to-red', 'to-blue']},
    {'allowed_instruction_ids': ['to-blue']},
    {'allowed_instruction_ids': ['to-blue', 'to-red', 'extra']},
    {'episode_ids': ['e2', 'e1']}, {'episode_ids': ['e1']},
    {'instructions': []}, {'extra': 1},
])
def test_invalid_board_record_is_rejected(patch):
    with pytest.raises(ValueError):
        _call([_record(**patch)])


def test_missing_keys_are_rejected():
    record = _record()
    del record['retry_number']
    with pytest.raises(ValueError):
        _call([record])
    child = _child()
    del child['verified']
    with pytest.raises(ValueError):
        _call([_record([child])])


@pytest.mark.parametrize('patch', [
    {'success': False}, {'released': False}, {'verified': False},
    {'episode_id': None}, {'success': 1}, {'started': 1},
    {'terminal_state': 'unknown'}, {'terminal_state': None},
    {'template_id': 'eval_e1'}, {'template_id': 'unknown'},
    {'not_attempted_reason_code': 'board_aborted'},
    {'episode_id': ''}, {'extra': 1},
])
def test_incomplete_or_invalid_adopted_child_is_rejected(patch):
    children = [_child(**patch), _child('to-red', 'e2')]
    with pytest.raises(ValueError):
        _call([_record(children)])


@pytest.mark.parametrize('patch', [
    {'rejection_reason_code': None},
    {'rejection_reason_code': 'unknown'},
    {'rejection_reason_code': 1},
])
def test_rejected_board_needs_allowed_reason(patch):
    with pytest.raises(ValueError):
        _call([_rejected(**patch)])


@pytest.mark.parametrize('patch', [
    {'success': False}, {'terminal_state': 'timeout'},
    {'released': False}, {'verified': False}, {'episode_id': 'e9'},
    {'not_attempted_reason_code': None},
    {'not_attempted_reason_code': 'unknown'},
    {'not_attempted_reason_code': 1},
])
def test_not_attempted_is_not_a_failure(patch):
    children = [_child(success=False, terminal_state='timeout'),
                _not_attempted(**patch)]
    with pytest.raises(ValueError):
        _call([_rejected(children)])


def test_duplicate_child_instruction_is_rejected():
    children = [_child(), _child(episode='e2')]
    record = _record(children, allowed_instruction_ids=['to-blue'])
    with pytest.raises(ValueError, match='指示別記録に重複'):
        _call([record])


@pytest.mark.parametrize('patch,match', [
    # 同じ候補の再試行を別行にしない（盤面IDは変えて候補IDだけ重ねる）
    ({'group_id': 'g2', 'retry_number': 1}, '候補ID'),
    ({'candidate_id': 'c2'}, '盤面ID'),   # 同じ盤面の二重計上
])
def test_candidate_and_board_are_unique(patch, match):
    other = _record([_child(episode='e3'), _child('to-red', 'e4')], **patch)
    with pytest.raises(ValueError, match=match):
        _call([_record(), other])


def test_episode_is_unique_within_and_across_boards():
    with pytest.raises(ValueError):
        _call([_record([_child(), _child('to-red', 'e1')])])
    other = _record([_child(episode='e2')], candidate_id='c2',
                    group_id='g2')
    with pytest.raises(ValueError):
        _call([_record(), other])
