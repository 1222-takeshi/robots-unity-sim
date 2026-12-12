"""実行せず、合成した全状態記録だけで 2 経路の比較を検査する。"""

from copy import deepcopy

import pytest

from so101_rl_env.rollout_record import build_record
from so101_rl_env.runner_identity_report import runner_identity_report


def _state(steps=0, *, attached=False, released=False, lifted=False):
    return dict(q=[0, 0, 0, 0, 0, 0.79], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0, 0, 0], attached=attached, lift_achieved=lifted,
                released=released, steps=steps, lift_streak=0)


def _row(state, *, transition='unchanged', grasp=False, release=False,
         truncated=False):
    return dict(step=state['steps'] - 1, observation_image_ref='observation.png',
                post_action_image_ref=None, distance_before_m=0.01,
                distance_after_m=0.01, action_before_gate=[0, 0, 0, 0, 0, 0.03],
                applied_action=[0, 0, 0, 0, 0, 0.03], gate_suppressed=False,
                discarded_chunk_actions=0, grasp_event=grasp, release_event=release,
                attachment_transition=transition, state_after=state,
                terminated=release, truncated=truncated)


def _record(task_id='task-1', success=True):
    if success:
        final = _state(3, released=True, lifted=True)
        rows = [_row(_state(1)),
                _row(_state(2, attached=True), transition='attached', grasp=True),
                _row(final, transition='detached', release=True)]
        rows[0].update(distance_before_m=0.05, gate_suppressed=True,
                       discarded_chunk_actions=2, applied_action=[0] * 6)
    else:
        final = _state(1)
        rows = [_row(final, grasp=True, truncated=True)]
    return build_record(
        task_id=task_id, task_fingerprint='a' * 64,
        provenance={'seed': 7, 'runner': 'declared-by-caller'},
        object_provenance={'sha256': 'b' * 64},
        gate_profile=dict(profile_label='暫定プロファイル',
                          close_gate_radius_m=0.04, gate_discard_chunk=True),
        initial_state=_state(), steps=rows,
        first_attachment_step=1 if success else None,
        terminal=dict(success=success, failure_stage=None if success else 'grasp',
                      steps=final['steps'], lift_achieved=final['lift_achieved'],
                      object_pos=final['object_pos'],
                      placed_distance_m=0.01 if success else None))


def _report(recovery, evaluation, expected=('task-1',), keys=('seed',)):
    return runner_identity_report(recovery, evaluation, expected_task_ids=expected,
                                  provenance_condition_keys=keys)


def test_identical_records_report_zero_differences_without_a_verdict():
    report = _report([_record()], [_record()])
    assert report['difference_direction'] == 'recovery_minus_evaluation'
    assert (report['expected_task_count'], report['compared_task_count'],
            report['success_mismatch_count']) == (1, 1, 0)
    assert not {'pass', 'verdict', 'tolerance', 'threshold'} & report.keys()
    task = report['tasks'][0]
    assert task['condition_mismatches'] == []
    assert task['provenance_condition_mismatches'] == []
    assert task['step_counts'] == {'recovery': 3, 'evaluation': 3,
                                   'difference': 0, 'compared': 3}
    assert task['missing_steps'] == {'recovery': [], 'evaluation': []}
    assert task['gate_suppressed_counts']['difference'] == 0
    assert [row['step'] for row in task['steps']] == [0, 1, 2]
    assert all(not any(row[key]) for row in task['steps']
               for key in ('action_before_gate_difference',
                           'applied_action_difference'))
    assert all(row['distance_before_difference_m'] == 0
               and row['distance_after_difference_m'] == 0
               and not row['gate_suppressed']['mismatch']
               for row in task['steps'])
    for summary in report['paths'].values():
        assert summary['terminal_record_count'] == 1
        assert (summary['terminated_count'], summary['truncated_count']) == (1, 0)


def test_raw_differences_and_condition_mismatches_are_kept():
    recovery, evaluation = _record(), _record()
    evaluation['steps'][0]['distance_before_m'] = 0.04
    evaluation['steps'][0]['action_before_gate'][5] = 0.01
    evaluation['steps'][0]['discarded_chunk_actions'] = 1
    for key in ('action_before_gate', 'applied_action'):
        evaluation['steps'][1][key][0] = -0.25
    evaluation['task_fingerprint'] = 'c' * 64
    evaluation['gate_profile']['profile_label'] = '別の暫定プロファイル'
    evaluation['initial_state']['q'][0] = 0.5
    evaluation['provenance'] = {'seed': 7.0, 'runner': 'other'}
    task = _report([recovery], [evaluation], keys=('seed', 'checkpoint'))['tasks'][0]
    assert task['condition_mismatches'] == [
        'task_fingerprint', 'gate_profile', 'initial_state']
    # 7 と 7.0 は型が違い、宣言外の runner は比べない。欠けたキーは欠落。
    assert task['provenance_condition_mismatches'] == ['seed']
    assert task['missing_provenance_condition_keys'] == {
        'recovery': ['checkpoint'], 'evaluation': ['checkpoint']}
    first, second = task['steps'][:2]
    assert first['distance_before_difference_m'] == pytest.approx(0.01)
    assert first['action_before_gate_difference'][5] == pytest.approx(0.02)
    assert first['discarded_chunk_actions_difference'] == 1
    assert second['applied_action_difference'][0] == 0.25
    assert task['discarded_chunk_action_counts'] == {
        'recovery': 2, 'evaluation': 1, 'difference': 1}


def test_length_success_and_gate_differences_are_not_hidden():
    report = _report([_record()], [_record(success=False)])
    task = report['tasks'][0]
    assert report['success_mismatch_count'] == 1
    assert report['failure_stage_mismatch_count'] == 1
    assert task['step_counts'] == {'recovery': 3, 'evaluation': 1,
                                   'difference': 2, 'compared': 1}
    assert task['missing_steps'] == {'recovery': [], 'evaluation': [1, 2]}
    assert task['gate_suppressed_counts'] == {
        'recovery': 1, 'evaluation': 0, 'difference': 1}
    assert task['steps'][0]['gate_suppressed'] == {
        'recovery': True, 'evaluation': False, 'mismatch': True}
    assert task['terminal']['recovery']['terminated'] is True
    assert task['terminal']['evaluation'] == {
        'success': False, 'failure_stage': 'grasp', 'steps': 1,
        'terminated': False, 'truncated': True}
    assert report['paths']['evaluation']['truncated_count'] == 1


def test_missing_unexpected_and_declared_order():
    report = _report(
        [_record('task-2'), _record('task-1'), _record('extra')],
        [_record('task-1'), _record('task-2')],
        expected=('task-1', 'task-2', 'task-3'))
    assert [task['task_id'] for task in report['tasks']] == ['task-1', 'task-2']
    assert report['compared_task_count'] == 2
    assert report['paths']['recovery']['record_count'] == 3
    assert report['paths']['recovery']['expected_present_count'] == 2
    assert report['paths']['recovery']['missing_task_ids'] == ['task-3']
    assert report['paths']['recovery']['unexpected_task_ids'] == ['extra']
    assert report['paths']['evaluation']['unexpected_task_ids'] == []


def test_explicit_empty_sample_and_condition_keys():
    report = _report([], [], expected=(), keys=())
    assert report['expected_task_count'] == report['compared_task_count'] == 0
    assert report['tasks'] == []


def test_inputs_are_not_mutated_or_aliased():
    recovery, expected = [_record()], ['task-1']
    before = deepcopy(recovery)
    report = _report(recovery, [_record()], expected=expected)
    expected.append('task-2')
    assert recovery == before
    assert report['expected_task_ids'] == ['task-1']


@pytest.mark.parametrize('field', ['expected_task_ids', 'provenance_condition_keys'])
def test_declaration_is_required(field):
    params = dict(expected_task_ids=(), provenance_condition_keys=())
    del params[field]
    with pytest.raises(TypeError, match=field):
        runner_identity_report([], [], **params)


@pytest.mark.parametrize('recovery,evaluation,expected,keys', [
    ('task-1', [], (), ()),                       # 文字列を記録の列にしない
    ([_record(), _record()], [], ('task-1',), ()),
    ([], [_record(), _record()], ('task-1',), ()),
    ([], [], ('task-1', 'task-1'), ()),
    ([], [], ('',), ()),
    ([], [], (1,), ()),
    ([], [], (), ('seed', 'seed')),
    ([], [], 'task-1', ()),
    ([{'trace': {}}], [], ('task-1',), ()),     # 評価 trace の形は受理しない
])
def test_structural_problems_are_rejected(recovery, evaluation, expected, keys):
    with pytest.raises(ValueError):
        _report(recovery, evaluation, expected=expected, keys=keys)


def test_unfinished_record_is_rejected_not_counted_as_terminal():
    record = _record(success=False)
    record['steps'][0]['truncated'] = False
    with pytest.raises(ValueError):
        _report([record], [_record(success=False)])


def test_unrepresentable_action_difference_keeps_the_report():
    recovery, evaluation = _record(), _record()
    for record, value in ((recovery, 1e308), (evaluation, -1e308)):
        for key in ('action_before_gate', 'applied_action'):
            record['steps'][1][key][0] = value
    report = _report([recovery], [evaluation])
    assert report['compared_task_count'] == 1
    assert report['tasks'][0]['steps'][1]['applied_action_difference'][0] == {
        'unrepresentable_difference': True,
        'recovery': 1e308, 'evaluation': -1e308}
    assert report['tasks'][0]['terminal']['success_mismatch'] is False
